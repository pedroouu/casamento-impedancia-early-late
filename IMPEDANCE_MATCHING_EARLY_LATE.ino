#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>

// =====================================================
// Controle Automático - Early-Late c/ Votação de Confiança e Mediana
// ESP32 + AD8302 + ADS1115 + Varicap
// =====================================================

Adafruit_ADS1115 ads;
#define I2C_SDA 21
#define I2C_SCL 22
#define ADS_ADDR 0x48

#define VMAG_CH 0   
#define VPHS_CH 1   
#define DAC_PIN 25  

// Parâmetros de Aquisição
const int N_SAMPLES = 20; 
const float VMAG_ADC_OFFSET = 0.000f;
const float VPHS_ADC_OFFSET = 0.000f;

const float VMAG_CENTER = 0.900f;
const float VMAG_SLOPE  = 0.030f;   
const float VPHS_CENTER = 0.900f;
const float VPHS_SLOPE  = 0.010f;
const float AMP_GAIN = 2.5198f;

const int DAC_MIN = 0;
const int DAC_MAX = 255;

enum TrackingState { SET_EARLY, READ_EARLY, SET_CENTER, READ_CENTER, SET_LATE, READ_LATE, CHECK_SWEEPS, ANALYZE };
TrackingState currentState = SET_EARLY;

// ===============================
// Variáveis de Controle Dinâmico
// ===============================
int dac_center = 128;         
int delta_dac = 12;           
int passo_atual = 6;

// Histerese Adaptativa
const float LIMIAR_RUIDO_GROSSO = 0.25f; 
// Removido o LIMIAR_RUIDO_FINO, o sistema agora busca continuamente o mínimo absoluto.

// Variáveis para busca dinâmica do menor Gamma
float menor_gamma_encontrado = 99.0f; 
int dac_do_menor_gamma = 0;
int contador_piora = 0; 

// Filtro Anti-Glitch (Debounce)
bool modo_fino = false;
int contador_perdas = 0;
const int MAX_PERDAS = 10;

// ==========================================
// Sistema de Votação e Telemetria
// ==========================================
int votos_esquerda = 0;
int votos_direita = 0;
const int VOTOS_NECESSARIOS = 3;

int sweeps_alvo = 3; 
int contador_busca = 0;

int sweep_count = 0;

float sum_vmag_l1 = 0.0f, sum_vmag_l2 = 0.0f, sum_vmag_l3 = 0.0f;
float sum_vphs_l2 = 0.0f;

float l1_early, l2_center, l3_late;
float vVMAG_l2, vVPHS_l2;

unsigned long lastTime = 0;
const int SETTLE_TIME_MS = 60;
const int SERIAL_DELAY_MS = 150;

// =====================================================
float readADSVoltage(uint8_t channel) {
  // Leitura por mediana:
  // realiza N_SAMPLES leituras, ordena os valores e retorna a mediana.
  // Para N_SAMPLES par, a mediana e a media dos dois valores centrais.
  // Essa estrategia reduz a influencia de leituras espurias sem depender
  // da hipotese de que apenas o maior e o menor valor sejam os outliers.
  float amostras[N_SAMPLES];

  for (int i = 0; i < N_SAMPLES; i++) {
    int16_t adc = ads.readADC_SingleEnded(channel);
    amostras[i] = ads.computeVolts(adc);
  }

  // Ordenacao por insercao. Para 20 amostras, e simples e suficiente.
  for (int i = 1; i < N_SAMPLES; i++) {
    float chave = amostras[i];
    int j = i - 1;

    while (j >= 0 && amostras[j] > chave) {
      amostras[j + 1] = amostras[j];
      j--;
    }

    amostras[j + 1] = chave;
  }

  if (N_SAMPLES % 2 == 0) {
    int meio = N_SAMPLES / 2;
    return (amostras[meio - 1] + amostras[meio]) / 2.0f;
  }

  return amostras[N_SAMPLES / 2];
}

float converterParaGamma(float vVMAG) {
  float diff_dB = (vVMAG - VMAG_CENTER) / VMAG_SLOPE;
  if (diff_dB > 30.0f) diff_dB = 30.0f;
  if (diff_dB < -30.0f) diff_dB = -30.0f;
  return diff_dB;
}

void aplicaDAC(int valor) {
  if (valor < DAC_MIN) valor = DAC_MIN;
  if (valor > DAC_MAX) valor = DAC_MAX;
  dacWrite(DAC_PIN, valor);
}

void imprimirStatus(const char* decisao) {
  float vD25 = (dac_center / 255.0f) * 3.3f;
  float vVaricapEstimado = vD25 * AMP_GAIN;

  float gamma_mag = powf(10.0f, l2_center / 20.0f);
  if (gamma_mag > 1.0f) gamma_mag = 1.0f;
  if (gamma_mag < 0.0f) gamma_mag = 0.0f;

  float phase_deg = 90.0f - ((vVPHS_l2 - VPHS_CENTER) / VPHS_SLOPE);
  if (phase_deg > 180.0f) phase_deg = 180.0f;
  if (phase_deg < 0.0f)   phase_deg = 0.0f;

  Serial.print(decisao);
  Serial.print(" | DAC = "); Serial.print(dac_center);
  Serial.print(" (L1:"); Serial.print(l1_early, 1);
  Serial.print(" L2:"); Serial.print(l2_center, 1);
  Serial.print(" L3:"); Serial.print(l3_late, 1);
  Serial.print(")");

  Serial.print(" | Vout = "); Serial.print(vD25, 3);
  Serial.print(" V | Vvar = "); Serial.print(vVaricapEstimado, 3);
  Serial.print(" V || VMAG = "); Serial.print(vVMAG_l2, 4);
  Serial.print(" V | Gamma = "); Serial.print(l2_center, 2);
  Serial.print(" dB | |Gamma| = "); Serial.print(gamma_mag, 4);
  Serial.print(" || VPHS = "); Serial.print(vVPHS_l2, 4);
  Serial.print(" V | Fase = "); Serial.print(phase_deg, 1);
  Serial.print(" graus");

  if (!modo_fino) {
      Serial.print(" | Ciclos na Busca: ");
      Serial.print(contador_busca);
  } else {
      Serial.print(" | Risco Perder Vale: ");
      Serial.print(contador_perdas);
      Serial.print("/");
      Serial.print(MAX_PERDAS);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Wire.begin(I2C_SDA, I2C_SCL);
  
  if (!ads.begin(ADS_ADDR)) {
    Serial.println("Erro: ADS1115 não encontrado!");
    while (1) delay(1000);
  }
  
  ads.setGain(GAIN_ONE);
  ads.setDataRate(RATE_ADS1115_860SPS);
  
  aplicaDAC(dac_center);

  Serial.println("==============================================");
  Serial.println("Rastreador de Minimo Absoluto (Continuo)");
  Serial.println("==============================================");
}

void loop() {
  switch (currentState) {
    case SET_EARLY:
      aplicaDAC(dac_center - delta_dac);
      lastTime = millis();
      currentState = READ_EARLY;
      break;
      
    case READ_EARLY:
      if (millis() - lastTime >= SETTLE_TIME_MS) {
        sum_vmag_l1 += (readADSVoltage(VMAG_CH) + VMAG_ADC_OFFSET);
        currentState = SET_CENTER;
      }
      break;

    case SET_CENTER:
      aplicaDAC(dac_center);
      lastTime = millis();
      currentState = READ_CENTER;
      break;
      
    case READ_CENTER:
      if (millis() - lastTime >= SETTLE_TIME_MS) {
        sum_vmag_l2 += (readADSVoltage(VMAG_CH) + VMAG_ADC_OFFSET);
        sum_vphs_l2 += (readADSVoltage(VPHS_CH) + VPHS_ADC_OFFSET);
        currentState = SET_LATE;
      }
      break;

    case SET_LATE:
      aplicaDAC(dac_center + delta_dac);
      lastTime = millis();
      currentState = READ_LATE;
      break;

    case READ_LATE:
      if (millis() - lastTime >= SETTLE_TIME_MS) {
        sum_vmag_l3 += (readADSVoltage(VMAG_CH) + VMAG_ADC_OFFSET);
        currentState = CHECK_SWEEPS;
      }
      break;

    case CHECK_SWEEPS:
      sweep_count++;
      
      if (sweep_count >= sweeps_alvo) {
        float avg_vmag_l1 = sum_vmag_l1 / (float)sweeps_alvo;
        vVMAG_l2          = sum_vmag_l2 / (float)sweeps_alvo;
        vVPHS_l2          = sum_vphs_l2 / (float)sweeps_alvo;
        float avg_vmag_l3 = sum_vmag_l3 / (float)sweeps_alvo;

        l1_early  = converterParaGamma(avg_vmag_l1);
        l2_center = converterParaGamma(vVMAG_l2);
        l3_late   = converterParaGamma(avg_vmag_l3);

        sum_vmag_l1 = 0.0f;
        sum_vmag_l2 = 0.0f;
        sum_vmag_l3 = 0.0f;
        sum_vphs_l2 = 0.0f;
        sweep_count = 0;
        
        currentState = ANALYZE;
      } else {
        currentState = SET_EARLY; 
      }
      break;

    case ANALYZE:
      String decisao_string = "";

      // ==========================================
      // LÓGICA DE TRANSIÇÃO E HISTERESE DINÂMICA
      // ==========================================
      if (!modo_fino) {
        contador_busca++;
        
        // 1. O sistema encontrou um valor MELHOR do que o recorde atual?
        if (l2_center < menor_gamma_encontrado) {
          menor_gamma_encontrado = l2_center; 
          dac_do_menor_gamma = dac_center;    
          contador_piora = 0;                 
        } 
        // 2. O valor começou a PIORAR em relação ao recorde encontrado?
        else if (l2_center > (menor_gamma_encontrado + 0.3f)) {
          contador_piora++;
          
          if (contador_piora >= 2) {
            modo_fino = true;                    
            dac_center = dac_do_menor_gamma;     
            
            contador_perdas = 0;
            contador_busca = 0;
            
            Serial.print("\n>>>>>>>> FUNDO DO VALE DETETADO! Retornando DAC para: ");
            Serial.print(dac_center);
            Serial.println(" <<<<<<<<\n");
          }
        }
      } else {
        // --- MODO FINO ATIVADO ---
        if (l2_center < menor_gamma_encontrado) {
            menor_gamma_encontrado = l2_center;
        }
        
        // Deteta a perda total do vale
        if (l2_center > (menor_gamma_encontrado + 3.0f)) {
          contador_perdas++;
          if (contador_perdas >= MAX_PERDAS) {
            modo_fino = false;
            votos_esquerda = 0;
            votos_direita = 0;
            contador_busca = 0;
            menor_gamma_encontrado = 99.0f; 
            contador_piora = 0;
            sweeps_alvo = 3;
            Serial.println("\n>>>>>>>> AVISO: Vale perdido! Voltando a Busca. <<<<<<<<\n");
          }
        } else {
          contador_perdas = 0; 
        }
      }

      if (!modo_fino) {
        // --- MODO BUSCA GROSSA ---
        sweeps_alvo = 3;
        
        if (l2_center <= 0.0f) {
            delta_dac = 6;
            passo_atual = 3;   
            decisao_string = "MEDIA: ";
        } else {
            delta_dac = 12;
            passo_atual = 6;   
            decisao_string = "BUSCA: ";
        }
        
        if (l1_early < (l3_late - LIMIAR_RUIDO_GROSSO)) {
          dac_center -= passo_atual;
          decisao_string += "Rampa Esq ";
        } 
        else if (l3_late < (l1_early - LIMIAR_RUIDO_GROSSO)) {
          dac_center += passo_atual;
          decisao_string += "Rampa Dir ";
        } 
        else {
          dac_center -= passo_atual;
          decisao_string += "Forca Var ";
        }
      } 
      else {
        // --- MODO SINTONIA FINA (CAÇADOR IMPLACÁVEL) ---
        passo_atual = 1;
        sweeps_alvo = 3;
        delta_dac = 3;
        
        if (contador_perdas > 0) {
          decisao_string = "FINO: Glitch Ign ";
        } else {
          float menor_gamma = fminf(l1_early, fminf(l2_center, l3_late));
          
          if (menor_gamma == l2_center) {
            // Se o centro é o melhor de todos, fica parado e limpa os votos.
            decisao_string = "NO FUNDO         ";
            votos_esquerda = 0;
            votos_direita = 0;
          } else {
            // Se as laterais estão melhores (mesmo que por apenas 0.01 dB), ele acumula votos para descer mais
            if (menor_gamma == l1_early) {
              votos_esquerda++;
              votos_direita = 0; 
              
              if (votos_esquerda >= VOTOS_NECESSARIOS) {
                dac_center -= passo_atual;
                decisao_string += "Move Esq   ";
                votos_esquerda = 0;
              } else {
                decisao_string += "Vota Esq   ";
              }
            } 
            else if (menor_gamma == l3_late) {
              votos_direita++;
              votos_esquerda = 0;
              
              if (votos_direita >= VOTOS_NECESSARIOS) {
                dac_center += passo_atual;
                decisao_string += "Move Dir   ";
                votos_direita = 0;
              } else {
                decisao_string += "Vota Dir   ";
              }
            }
          }
        }
      }

      imprimirStatus(decisao_string.c_str());

      if (dac_center < DAC_MIN + delta_dac) dac_center = DAC_MIN + delta_dac;
      if (dac_center > DAC_MAX - delta_dac) dac_center = DAC_MAX - delta_dac;

      delay(SERIAL_DELAY_MS); 
      currentState = SET_EARLY; 
      break;
  }
}
