/*==============================================================================
  CONTROLADOR DE TEMPERATURA (CHR) COM REFERENCE RATE LIMITER - ESP32
  ------------------------------------------------------------------------------
  Projeto : Controlador de temperatura p/ aquecedor  24 V
  Autor   : Larissa Viana
  Núcleo  : ESP32
  Versão  : 3.3

   ---------------------------------------------------------------------------
  ESTRUTURA DE CONTROLE (idêntica ao script MATLAB), toda em KELVIN:

    1) Temperatura medida (MAX31865) --> convertida para Kelvin
    2) Filtro passa-baixa da medição (tau_Tf) --> T_filt  (scheduling E erro)
    3) REFERENCE RATE LIMITER: a referência efetiva "escorrega" rumo ao
       setpoint desejado limitada a dTref_max (K/min)  --> Tref
    4) FEEDFORWARD:  V0 = curva_camara(Tref)     (tensão de regime p/ Tref)
    5) SCHEDULING :  Vsched = curva_camara(T_filt)
                     Kp,Ki,Kd = interp(V_id, ganhos_CHR, Vsched)
    6) PID (forma paralela, derivada filtrada), com o erro sobre a temperatura
       FILTRADA:     e = Tref - T_filt
                     u_pid = Kp*e + Ki*∫e + Kd*d(e)/dt
    7) SAÍDA:        u = V0 + u_pid   --> satura em [0, U_MAX] V
                     --> limitador de TAXA (DU_MAX_V_S) --> DAC (MCP4725)
    8) ANTI-WINDUP:  integração condicional (só integra quando não satura
                     empurrando contra o limite; o limitador de taxa também
                     conta como saturação)

  Malha de corrente (OPA333 -> ADS1115): apenas MONITORAMENTO.

  ---------------------------------------------------------------------------
   Ganhos CHR-PID já calculados a partir dos dados identificados:
      Kp = 0.6*tau/(K*L) ; Ti = tau ; Td = 0.5*L ; Ki = Kp/Ti ; Kd = Kp*Td

  ---------------------------------------------------------------------------
  Bibliotecas (Gerenciador de Bibliotecas do Arduino IDE):
     - Adafruit MAX31865 library
     - Adafruit MCP4725
     - Adafruit ADS1X15
     (Adafruit BusIO entra como dependência)
==============================================================================*/

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_MAX31865.h>
#include <Adafruit_MCP4725.h>
#include <Adafruit_ADS1X15.h>

/*==============================================================================
  TIPOS 
==============================================================================*/
// Resultado do monitoramento de corrente/potência (ADS1115).
struct Monitoramento {
  float v_corrente;   // amostra do OPA333 (A0)         [V]
  float v_r8;         // tensão sobre R8, lida no A0    [V]
  float corrente_A;   // I = V_R8 / R8                  [A]
  float potencia_W;   // estimativa                     [W]
};

/*==============================================================================
  1) PINOS E ENDEREÇOS
==============================================================================*/
#define I2C_SDA        21
#define I2C_SCL        22
#define ADDR_MCP4725   0x60      // DAC (verifique pino A0 do módulo)
#define ADDR_ADS1115   0x48      // ADC (ADDR -> GND)

#define MAX31865_CS    32        

// ---- MAX31865 / PT100 ----
#define RTD_NOMINAL    100.0     // PT100 = 100 Ω @0°C
#define RTD_RREF       430.0     // Resistor de referência (Adafruit PT100 = 430)
#define RTD_WIRES      MAX31865_4WIRE   // 4 fios

// ---- MCP4725 (DAC) ----
#define DAC_MAX_COUNT  4095      // 12 bits (0..fundo de escala)

const float HEATER_SLOPE     = 24.15854f;   // V no aquecedor por VOLT no DAC
const float HEATER_INTERCEPT = -0.01325f;   // intercepto (V) — desprezível (~0)

/*==============================================================================
  2) PERÍODO DE AMOSTRAGEM x TEMPO DOS CONVERSORES
  ------------------------------------------------------------------------------
  O Ts não pode ser menor que o tempo de conversão dos periféricos
  A simulação em MATLAB usou dt = 1 s (planta térmica lenta, tau ~34..75 s),
  mantido Ts = 1 s por padrão.
==============================================================================*/
#define T_MAX31865_MS   70
#define T_ADS1115_MS    18
#define T_MCP4725_MS     1
#define T_MARGEM_MS     11
const unsigned long Ts_MIN_ms =
      T_MAX31865_MS + T_ADS1115_MS + T_MCP4725_MS + T_MARGEM_MS;   

float         Ts    = 1.0f;                 // 1 s (igual ao dt do MATLAB)
unsigned long Ts_ms = (unsigned long)(Ts * 1000.0f);

/*==============================================================================
  3) LIMITES E PARÂMETROS (iguais ao MATLAB)
==============================================================================*/
const float U_MIN = 0.0f;                   // saída mínima (V)
const float U_MAX = 21.8f;                  // saída máxima (V)

// Limitador de TAXA da saída: o comando não pode variar mais que isto por segundo.
const float DU_MAX_V_S = 2.0f;              // V/s

float       rampa_Kmin = 10.0f;             // K/min (slope no boot)
const float RAMPA_MIN  = 0.1f;              // slope mínimo
const float RAMPA_MAX  = 14.0f;             // slope MÁXIMO aceito pelo comando 'G'
const bool  RATE_LIMITER_ON = true;         // liga o limitador de taxa da referência

// Filtro da temperatura medida (usado no scheduling E no erro do PID)   T_filt
// 10 s: o ruído da medição varia em ~1 s e a planta em dezenas de s (tau 34..75 s),
// então este filtro separa o ruído da temperatura real sem atrasar o controle.
const float tau_Tf = 10.0f;                 // s   (era 5.0)

// Filtro do termo derivativo   D_filt
const float tau_Df = 10.0f;                 // s

// Limites de segurança dos ganhos (clamp em tempo real, igual ao MATLAB)
const float KP_MAX = 10.0f;
const float KI_MAX = 0.2f;
const float KD_MAX = 5.0f;

// Proteção térmica: acima disso, desliga a saída
const float TEMP_MAX_K = 600.0f;            // ~327 °C

// ---- Critério de ESTABILIZAÇÃO  ----
// Avisa quando a temperatura ficou dentro da faixa por um tempo contínuo, para
// trocar de patamar por critério objetivo em vez de cronômetro no olho.
float               TOL_ESTAVEL_K  = 0.5f;    // faixa de |T_estab - SP| [K]  (comando 'E')
const unsigned long T_ESTAVEL_MS   = 30000;   // tempo contínuo dentro da faixa [ms]
const float         tau_Estavel    = 60.0f;   // constante do filtro do critério [s]

// ---- Critério de ACOMODAÇÃO TÉRMICA  --
const float tau_uRapido  = 30.0f;    // s
const float tau_uLento   = 120.0f;   // s
float       TOL_ACOMODA  = 0.02f;    // |u30-u120| / u120  
const float U_BASE_MIN   = 0.2f;     // piso do denominador, p/ u pequeno

/*==============================================================================
  4) DADOS IDENTIFICADOS E GANHOS CHR-PID (pré-calculados)
==============================================================================*/
#define N_ID 9
const float V_id[N_ID] = { 2, 4, 6, 8, 10, 12, 16, 20, 24 };

// Ganhos CHR-PID = 0.6*tau/(K*L) ; Ki=Kp/tau ; Kd=Kp*0.5*L
const float Kp_CHR[N_ID] = {
  32.578169f, 12.740468f, 8.663742f, 3.716980f, 5.237568f,
   4.490624f,  3.518965f, 3.422614f, 7.047177f };
const float Ki_CHR[N_ID] = {
   0.435648f,  0.202890f, 0.143162f, 0.066420f, 0.101948f,
   0.093485f,  0.083909f, 0.091991f, 0.207490f };
const float Kd_CHR[N_ID] = {
  20.260363f,  7.288185f, 4.844331f, 3.669960f, 2.996151f,
   2.568862f,  2.013024f, 1.656545f, 1.465460f };

/*==============================================================================
  5) CURVA DA CÂMARA  T(K) <-> V(V)   (feedforward e scheduling)
==============================================================================*/
#define N_CAM 19
const float V_cam[N_CAM] = {
  2, 4, 6, 8, 9, 10, 10.5, 11, 11.5, 12,
  12.5, 13, 13.5, 14, 14.5, 15, 15.5, 16, 16.5 };
const float T_cam[N_CAM] = {
  293.75, 308.30, 329.85, 354.36, 387.37, 414.98, 436.74, 446.96, 455.67, 470.08,
  480.29, 493.48, 507.99, 519.52, 529.53, 539.06, 552.83, 558.40, 571.08 };


/*==============================================================================
  6) MONITORAMENTO (ADS1115) - apenas medição
==============================================================================*/
const float R8_OHM = 4.7f;                  

const adsGain_t ADS_GAIN = GAIN_TWO;        // ±2,048 V

/*==============================================================================
  7) OBJETOS DE HARDWARE
==============================================================================*/
Adafruit_MAX31865 maxRTD = Adafruit_MAX31865(MAX31865_CS);
Adafruit_MCP4725  dac;
Adafruit_ADS1115  ads;

/*==============================================================================
  8) ESTADO DO CONTROLADOR
==============================================================================*/
float setpoint_K   = 300.0f;   // Setpoint DESEJADO (Kelvin)
bool  modoAutomatico = false;  // só entra em AUTO pelo comando 'A'
float saidaManual  = 0.0f;     // Tensão manual (0..21,8 V) em malha aberta

// ---- Estado OCIOSO (boot) ----------------------------------------------------
// No boot o firmware não controla nada: fica só lendo a temperatura da câmara,
// com a saída em zero. Sai desse estado quando mandar 'A' (automático) ou
// 'M<V>' (manual). O comando 'O' volta para cá a qualquer momento.
bool  modoOcioso       = true;
bool  setpointDefinido = false;   // 'A' é recusado enquanto ninguém definiu S<K>

float Tref_usada   = 293.15f;  // Referência efetiva (após rate limiter) [K]
float Tref_f       = 293.15f;  // Referência passada pelo MESMO filtro da medida [K]
float T_filt       = 293.15f;  // Temperatura filtrada p/ scheduling [K]
float integral     = 0.0f;
float erro_ant     = 0.0f;
float D_filt       = 0.0f;
float u_saida      = 0.0f;     // Saída atual (V)
bool  falhaSensor  = false;
bool  controladorSemeado = false;

// Estado do indicador de estabilização (informativo)
bool          estavel       = false;
unsigned long tDentroFaixa  = 0;
float         T_estab       = 293.15f;   // temperatura com o filtro lento do critério
bool          rampaTerminou = false;     // a rampa já encostou no setpoint?
float         setpointAnterior = 0.0f;   // para detectar troca de setpoint
float         u_rapido      = 0.0f;      // u filtrado com tau_uRapido
float         u_lento       = 0.0f;      // u filtrado com tau_uLento
float         derivaRel     = 0.0f;      // |u30-u120|/u120 do último ciclo
bool          acomodado     = false;     // temperatura estável E comando parado

// ---- Marcador de eventos no log (comando 'X <texto>') ----
// Cada 'X' incrementa o contador e imprime uma linha '# EVENTO'. O contador
// também vai para o CSV, então dá para localizar exatamente em que amostra a
// perturbação foi aplicada, sem precisar procurar o evento no olho depois.
uint16_t contadorEvento = 0;

// Últimas leituras (cada conversor lido 1x por ciclo)
float ultimaTempC    = 20.0f;
float ultimaCorrente = 0.0f;
float ultimaPotencia = 0.0f;
float ultimaVr8      = 0.0f;   // tensão crua do shunt, sem grampo (diagnóstico)

unsigned long tPassoAnterior = 0;
unsigned long tTelemetria    = 0;
// Marca que o laço de controle produziu um resultado novo. A telemetria só
// imprime quando este flag está levantado, de modo que nunca saia duas linhas
// do mesmo ciclo.
bool          cicloNovo      = false;
unsigned long periodoTelemetria = 1000;    // ms (nunca menor que Ts_ms)

// ---- Depuração: todos os sinais internos do último ciclo ----
struct DebugPID {
  float Tref, Tref_f, T_filt, V0, Vsched;
  float Kp, Ki, Kd;
  float erro, P, I, D;
  float u_pid, u_unsat, u_sat, integral;
  bool  saturou;
};
DebugPID dbg = {};    // zera todos os campos
// O padrão é o CSV, que é o formato que a interface lê. Mande 'V1' se quiser
// o bloco de depuração, com todos os sinais internos, legível na tela.
bool verbose = false;        // false = CSV (padrão) | true = bloco DBG legível

/*==============================================================================
  9) FUNÇÕES AUXILIARES
==============================================================================*/

// Interpolação linear em tabela com x crescente; extrapolação = constante (clamp)
float interpLin(const float* x, const float* y, int n, float xq) {
  if (xq <= x[0])     return y[0];
  if (xq >= x[n - 1]) return y[n - 1];
  for (int i = 0; i < n - 1; i++) {
    if (xq >= x[i] && xq <= x[i + 1]) {
      float frac = (xq - x[i]) / (x[i + 1] - x[i]);
      return y[i] + frac * (y[i + 1] - y[i]);
    }
  }
  return y[n - 1];
}

// Curva da câmara: temperatura (K) -> tensão de regime (V), limitada à faixa
float temperaturaParaTensao(float T_K) {
  float v = interpLin(T_cam, V_cam, N_CAM, T_K);
  if (v < V_cam[0])         v = V_cam[0];
  if (v > V_cam[N_CAM - 1]) v = V_cam[N_CAM - 1];
  return v;
}

// Tensão desejada no aquecedor (0..U_MAX V) -> contagem do DAC (0..4095).
// O intercepto é omitido de propósito para que u=0 resulte em code=0 (desligado).
// Faixa útil: u = 0..21,8 V -> Vdac = 0..0,902 V -> code = 0..1120 (27 % do DAC).
const float VREF_DAC = 3.30f;   // alimentação do MCP4725 (V) — medida: 3,301 V

uint16_t tensaoParaDAC(float u) {
  if (u < U_MIN) u = U_MIN;
  if (u > U_MAX) u = U_MAX;
  float Vdac = u / HEATER_SLOPE;                 // tensão NO DAC, em VOLTS
  if (Vdac < 0.0f)      Vdac = 0.0f;
  if (Vdac > VREF_DAC)  Vdac = VREF_DAC;
  uint32_t count = (uint32_t)(Vdac / VREF_DAC * DAC_MAX_COUNT + 0.5f);
  if (count > DAC_MAX_COUNT) count = DAC_MAX_COUNT;
  return (uint16_t)count;
}

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// Semeia o estado do controlador com a temperatura atual (partida suave)
void semearControlador(float T_atual_K) {
  Tref_usada = T_atual_K;    // referência começa na temperatura atual
  Tref_f     = T_atual_K;    // idem para a referência filtrada
  T_filt     = T_atual_K;
  T_estab    = T_atual_K;    // o filtro do critério também parte da temperatura atual
  rampaTerminou = false;     // entrando em automático, uma rampa nova vai começar
  tDentroFaixa  = 0;
  estavel       = false;
  u_rapido      = u_saida;   // os dois filtros de u partem do comando atual, para
  u_lento       = u_saida;   // não arrastarem um transitório artificial do boot
  acomodado     = false;
  integral   = 0.0f;
  erro_ant   = 0.0f;
  D_filt     = 0.0f;
  controladorSemeado = true;
}


/*==============================================================================
  10) NÚCLEO DO CONTROLADOR LPV-PID (todo em KELVIN)
      Recebe a medição em Kelvin e o dt real; retorna a saída u (V).
==============================================================================*/
float calculaControle(float Tmed_K, float dt) {

  // Coeficientes dos filtros (dependem do dt real)
  float alpha_Tf = dt / (tau_Tf + dt);
  float alpha_Df = dt / (tau_Df + dt);

  // ---- (2) Filtro da medição para o scheduling ----
  T_filt += alpha_Tf * (Tmed_K - T_filt);

  // ---- (3) Reference Rate Limiter ----
  if (RATE_LIMITER_ON) {
    float dTref_max_step = (rampa_Kmin / 60.0f) * dt;       // K por passo (slope atual)
    float erro_ref = setpoint_K - Tref_usada;
    erro_ref = clampf(erro_ref, -dTref_max_step, dTref_max_step);
    Tref_usada += erro_ref;
  } else {
    Tref_usada = setpoint_K;      // sem limitador: segue o setpoint direto
  }
  float Tref = Tref_usada;

  // ---- (4) Feedforward e (5) Scheduling ----
  float V0     = temperaturaParaTensao(Tref);      // tensão de regime p/ Tref
  float Vsched = temperaturaParaTensao(T_filt);    // ponto de operação p/ ganhos

  float Kp = interpLin(V_id, Kp_CHR, N_ID, Vsched);
  float Ki = interpLin(V_id, Ki_CHR, N_ID, Vsched);
  float Kd = interpLin(V_id, Kd_CHR, N_ID, Vsched);

  // Clamp de segurança dos ganhos (igual ao MATLAB)
  Kp = clampf(Kp, 0.0f, KP_MAX);
  Ki = clampf(Ki, 0.0f, KI_MAX);
  Kd = clampf(Kd, 0.0f, KD_MAX);

  // ---- (6) PID (derivada sobre o erro, filtrada) ----
    Tref_f += alpha_Tf * (Tref - Tref_f);

  float erro  = Tref_f - T_filt;
  float D_raw = (erro - erro_ant) / dt;
  D_filt += alpha_Df * (D_raw - D_filt);

  float P = Kp * erro;
  float I = Ki * integral;
  float D = Kd * D_filt;

  float u_pid   = P + I + D;
  float u_unsat = V0 + u_pid;            // (7) feedforward + correção

  // ---- Saturação ----
  float u_sat = clampf(u_unsat, U_MIN, U_MAX);

  // ---- Limitador de taxa da saída (u_saida ainda guarda o ciclo anterior) ----
  float du_max = DU_MAX_V_S * dt;
  u_sat = clampf(u_sat, u_saida - du_max, u_saida + du_max);

  // ---- (8) Anti-windup por integração condicional (idêntico ao MATLAB) ----
  bool naoSaturou = (u_unsat == u_sat);
  if ( naoSaturou ||
      (u_sat == U_MAX && erro < 0.0f) ||
      (u_sat == U_MIN && erro > 0.0f) ) {
    integral += erro * dt;
  }

  // ---- Registra todos os sinais internos para depuração ----
  dbg.Tref = Tref;   dbg.Tref_f = Tref_f;  dbg.T_filt = T_filt;
  dbg.V0 = V0;       dbg.Vsched = Vsched;
  dbg.Kp = Kp;       dbg.Ki = Ki;          dbg.Kd = Kd;
  dbg.erro = erro;   dbg.P = P;            dbg.I = I;     dbg.D = D;
  dbg.u_pid = u_pid; dbg.u_unsat = u_unsat; dbg.u_sat = u_sat;
  dbg.integral = integral;                 dbg.saturou = !naoSaturou;

  erro_ant = erro;
  return u_sat;
}

/*==============================================================================
  11) LEITURA DE TEMPERATURA (MAX31865) - retorna °C
==============================================================================*/
float lerTemperaturaC() {
  float tempC = maxRTD.temperature(RTD_NOMINAL, RTD_RREF);
  uint8_t fault = maxRTD.readFault();
  if (fault) {
    falhaSensor = true;
    Serial.print(F("# FALHA MAX31865 (0x")); Serial.print(fault, HEX); Serial.println(F(")"));
    maxRTD.clearFault();
  } else {
    falhaSensor = false;
  }
  return tempC;
}

/*==============================================================================
  12) MONITORAMENTO DE CORRENTE/POTÊNCIA (ADS1115) - apenas medição
==============================================================================*/
Monitoramento lerMonitoramento() {
  Monitoramento m;
  int16_t rawR8 = ads.readADC_SingleEnded(0);   // V_R8 no A0 (saída do seguidor OPA333)
  m.v_r8       = ads.computeVolts(rawR8);         // leitura CRUA, sem correção
  m.v_corrente = m.v_r8;                          // mesmo sinal
  m.corrente_A = m.v_r8 / R8_OHM;                 // I_emissor = V_R8 / R8
  m.potencia_W = m.corrente_A * u_saida;     // ou pela tensao medida no resistor
  return m;
}

/*==============================================================================
  13) COMANDOS PELA SERIAL
    S <K>   -> setpoint desejado em KELVIN       ex: S 450
    A       -> modo AUTOMÁTICO (LPV-PID)
    M <V>   -> modo MANUAL, saída em Volts        ex: M 8.0
    R       -> re-semeia o controlador (parte da temperatura atual)
    T <ms>  -> período de telemetria
    ?       -> estado atual
==============================================================================*/
void processaSerial() {
  if (!Serial.available()) return;
  String linha = Serial.readStringUntil('\n');
  linha.trim();
  if (linha.length() == 0) return;

  char cmd = linha.charAt(0);
  float valor = linha.substring(1).toFloat();

  switch (toupper(cmd)) {
    case 'S':
      setpoint_K = valor;
      setpointDefinido = true;
      Serial.print(F("# Setpoint = ")); Serial.print(setpoint_K); Serial.print(F(" K ("));
      Serial.print(setpoint_K - 273.15f); Serial.println(F(" C)"));
      if (modoOcioso) Serial.println(F("#   (ainda OCIOSO - mande 'A' para comecar a controlar)"));
      break;
    case 'G':                                   // slope (taxa da rampa) em K/min
      rampa_Kmin = clampf(valor, RAMPA_MIN, RAMPA_MAX);
      if (rampa_Kmin != valor) Serial.println(F("# Slope fora da faixa (0,1 a 14 K/min): limitado ao extremo"));
      Serial.print(F("# Slope = ")); Serial.print(rampa_Kmin); Serial.println(F(" K/min"));
      break;
    case 'H':                                   // Hold: congela a rampa na temperatura atual
      setpoint_K = Tref_usada;
      Serial.print(F("# HOLD em ")); Serial.print(setpoint_K); Serial.println(F(" K"));
      break;
    case 'A':
      // Recusa entrar em automatico sem um setpoint escolhido: evita que um
      // "executar" acidental leve a camara para o valor default de 300 K.
      if (!setpointDefinido) {
        Serial.println(F("# RECUSADO: defina o setpoint primeiro com S<K>  (ex: S 450)"));
        break;
      }
      // Só re-semeia se estava em MANUAL ou OCIOSO.
      if (!modoAutomatico || modoOcioso) controladorSemeado = false;
      modoOcioso     = false;
      modoAutomatico = true;
      Serial.print(F("# Modo AUTOMATICO (LPV-PID) | SP = ")); Serial.print(setpoint_K, 1);
      Serial.print(F(" K | slope = ")); Serial.print(rampa_Kmin, 1); Serial.println(F(" K/min"));
      break;
    case 'M':
      modoOcioso = false;
      modoAutomatico = false;
      saidaManual = clampf(valor, U_MIN, U_MAX);  // mesma faixa do automático: 0..21,8 V
      if (saidaManual != valor) Serial.println(F("# Saida manual fora da faixa (0 a 21,8 V): limitada ao extremo"));
      Serial.print(F("# Modo MANUAL, saida = ")); Serial.print(saidaManual); Serial.println(F(" V"));
      break;
    case 'O':                                   // volta ao estado OCIOSO
      modoOcioso     = true;
      modoAutomatico = false;
      saidaManual    = 0.0f;
      controladorSemeado = false;
      Serial.println(F("# Modo OCIOSO: saida em ZERO, apenas lendo a temperatura"));
      break;
    case 'X': {                                 // marcador de evento no log
      contadorEvento++;
      String txt = linha.substring(1); txt.trim();
      Serial.print(F("# EVENTO ")); Serial.print(contadorEvento);
      Serial.print(F(" t=")); Serial.print(millis());
      if (txt.length()) { Serial.print(' '); Serial.print(txt); }
      Serial.println();
      break;
    }
    case 'R':
      controladorSemeado = false;
      Serial.println(F("# Controlador re-semeado"));
      break;
    case 'T':                                   // período de telemetria (ms)
      // Nunca menor que o período de amostragem: a telemetria só tem dado novo
      // uma vez por ciclo de controle.
      periodoTelemetria = (valor < (float)Ts_ms) ? Ts_ms : (unsigned long)valor;
      Serial.print(F("# Telemetria a cada ")); Serial.print(periodoTelemetria); Serial.println(F(" ms"));
      break;
    case 'D':                                   // tolerância da deriva do comando
      if (valor > 0.0f) TOL_ACOMODA = valor / 100.0f;   // informada em %
      Serial.print(F("# Tolerancia de deriva do comando = "));
      Serial.print(100.0f * TOL_ACOMODA, 2); Serial.println(F(" %"));
      break;
    case 'E':                                   // tolerância do critério de estabilidade
      if (valor > 0.0f) TOL_ESTAVEL_K = valor;
      Serial.print(F("# Tolerancia de estabilidade = ")); Serial.print(TOL_ESTAVEL_K, 2);
      Serial.println(F(" K"));
      break;
    case 'V':                                   // V (alterna) | V1 verbose ON | V0 CSV
      if (linha.length() > 1) verbose = (valor != 0.0f);
      else                    verbose = !verbose;
      Serial.print(F("# Verbose (depuracao) = ")); Serial.println(verbose ? "ON" : "OFF");
      break;
    case '?':
      Serial.print(F("# SP=")); Serial.print(setpoint_K);
      Serial.print(F("K")); if (!setpointDefinido) Serial.print(F("(nao definido)"));
      Serial.print(F(" Tref=")); Serial.print(Tref_usada);
      Serial.print(F(" Modo=")); Serial.print(modoOcioso ? "OCIOSO" : (modoAutomatico ? "AUTO" : "MAN"));
      Serial.print(F(" slope=")); Serial.print(rampa_Kmin, 1); Serial.print(F("K/min"));
      Serial.print(F(" u=")); Serial.print(u_saida); Serial.print(F("V"));
      Serial.print(F(" evt=")); Serial.print(contadorEvento);
      Serial.print(F(" est=")); Serial.print(estavel ? 1 : 0);
      Serial.print(F(" acom=")); Serial.print(acomodado ? 1 : 0);
      Serial.print(F(" deriva=")); Serial.print(100.0f * derivaRel, 2);
      Serial.println(F("%"));
      break;
    default:
      Serial.println(F("# Comando desconhecido"));
  }
}

/*==============================================================================
  14) SETUP
==============================================================================*/
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n# ==================================================="));
  Serial.println(F("#  Controlador LPV-PID (CHR) + Reference Rate Limiter"));
  Serial.println(F("#  ESP32 | trabalho em KELVIN"));
  Serial.println(F("# ==================================================="));

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  maxRTD.begin(RTD_WIRES);
  maxRTD.enableBias(true);
  maxRTD.enable50Hz(false);     // filtro de rede em 60 Hz.

  if (!dac.begin(ADDR_MCP4725)) Serial.println(F("# ERRO: MCP4725 nao encontrado!"));
  dac.setVoltage(0, false);     // aquecedor desligado no boot

  if (!ads.begin(ADDR_ADS1115)) Serial.println(F("# ERRO: ADS1115 nao encontrado!"));
  ads.setGain(ADS_GAIN);
  ads.setDataRate(RATE_ADS1115_128SPS);

  // Trava do Ts ao mínimo dos conversores
  if (Ts_ms < Ts_MIN_ms) {
    Serial.print(F("# AVISO: Ts < minimo dos conversores. Ajustando p/ "));
    Serial.print(Ts_MIN_ms); Serial.println(F(" ms"));
    Ts_ms = Ts_MIN_ms;
    Ts    = Ts_ms / 1000.0f;
  }
  Serial.print(F("# Ts efetivo = ")); Serial.print(Ts_ms); Serial.println(F(" ms"));
  Serial.println(F("# -------------------------------------------------------------"));
  Serial.println(F("#  ESTADO INICIAL: OCIOSO - saida em ZERO, apenas lendo a camara."));
  Serial.println(F("#  Para comecar:   1) S<K> escolhe o destino   2) A entra em automatico"));
  Serial.println(F("#  'A' e RECUSADO enquanto nenhum setpoint tiver sido definido."));
  Serial.println(F("# -------------------------------------------------------------"));
  Serial.print(F("# Slope inicial = ")); Serial.print(rampa_Kmin, 1);
  Serial.print(F(" K/min (maximo aceito pelo 'G': ")); Serial.print(RAMPA_MAX, 1);
  Serial.println(F(" K/min)"));
  Serial.println(F("# Comandos: S<K> destino | G<K/min> slope | H hold | A auto | M<V> manual"));
  Serial.println(F("#           O ocioso | X<texto> marca evento no log"));
  Serial.println(F("#           R reset | V/V0/V1 depura | T<ms> telemetria | ? estado"));
  Serial.println(F("# Corrente: ADS1115 em +-2,048 V (13,3 uA/bit). A linha DBG mostra 'Vr8',"));
  Serial.println(F("#   a tensao CRUA do shunt: compare com u/24,159 para ver se o laco de"));
  Serial.println(F("#   corrente esta entregando o comandado."));
  Serial.println(F("# Verbose ON: linha 'DBG' com todos os sinais internos."));
  Serial.println(F("# Verbose OFF: CSV, uma linha por ciclo de controle."));
  // O '#' na frente e proposital: a interface descarta as linhas comentadas e
  // escreve o proprio cabecalho no arquivo. Se voce trocar as colunas aqui,
  // troque tambem a lista de nomes da interface.
  Serial.println(F("#   t_ms,setpoint_K,Tref_K,temp_K,temp_C,u_V,V0_V,dac,corrente_A,potencia_W,"
                   "falha,modo,estavel,evt"));
  Serial.println(F("#   falha: 1 = leitura invalida (valor retido) | modo: 0 ocioso, 1 auto, 2 manual"));
  Serial.println(F("#   estavel: criterio informativo | evt: contador do comando 'X'"));
  Serial.print(F("# Estabilizacao: avisa quando |T-SP| < ")); Serial.print(TOL_ESTAVEL_K, 1);
  Serial.print(F(" K por "));   Serial.print(T_ESTAVEL_MS / 1000);
  Serial.println(F(" s (media de 60 s; informativo, nao altera o controle)"));
  Serial.println(F("#           E<K> ajusta essa tolerancia em tempo real (ex: E1.0)"));
  Serial.println(F("# Acomodacao: segundo indicador, exige a temperatura estavel E o comando"));
  Serial.print(F("#   parado (deriva <= "));   Serial.print(100.0f * TOL_ACOMODA, 2);
  Serial.println(F(" %). Ajuste com D<%> (ex: D1.0). A temperatura e"));
  Serial.println(F("#   regulada e sempre parece acomodada: quem revela o equilibrio e o esforco."));

  Serial.print(F("# CFG v3.3 Ts_ms="));        Serial.print(Ts_ms);
  Serial.print(F(" tau_Tf="));                 Serial.print(tau_Tf, 1);
  Serial.print(F(" tau_Df="));                 Serial.print(tau_Df, 1);
  Serial.print(F(" tau_Estavel="));            Serial.print(tau_Estavel, 1);
  Serial.print(F(" slope_Kmin="));             Serial.print(rampa_Kmin, 1);
  Serial.print(F(" rate_limiter="));           Serial.print(RATE_LIMITER_ON ? 1 : 0);
  Serial.print(F(" du_max_V_s="));             Serial.print(DU_MAX_V_S, 2);
  Serial.print(F(" U_MAX="));                  Serial.print(U_MAX, 2);
  Serial.print(F(" telemetria_ms="));          Serial.print(periodoTelemetria);
  Serial.print(F(" heater_slope="));           Serial.print(HEATER_SLOPE, 5);
  Serial.print(F(" vref_dac="));               Serial.print(VREF_DAC, 3);
  Serial.print(F(" R8="));                     Serial.print(R8_OHM, 2);
  Serial.print(F(" KP_MAX="));                 Serial.print(KP_MAX, 2);
  Serial.print(F(" KI_MAX="));                 Serial.print(KI_MAX, 3);
  Serial.print(F(" KD_MAX="));                 Serial.print(KD_MAX, 2);
  Serial.print(F(" tol_estavel_K="));          Serial.print(TOL_ESTAVEL_K, 2);
  Serial.print(F(" t_estavel_s="));            Serial.print(T_ESTAVEL_MS / 1000);
  Serial.print(F(" tol_acomoda_pct="));        Serial.print(100.0f * TOL_ACOMODA, 2);
  Serial.print(F(" erro_sobre=T_filt"));
  Serial.println(F(" ref_filtrada=1"));

  tPassoAnterior = millis();
  tTelemetria    = millis();
}

/*==============================================================================
  15) LOOP PRINCIPAL
==============================================================================*/
void loop() {

  processaSerial();
  unsigned long agora = millis();

  // ---- Laço de controle a cada Ts (cada conversor lido 1x) ----
  if (agora - tPassoAnterior >= Ts_ms) {
    float dt = (agora - tPassoAnterior) / 1000.0f;
    tPassoAnterior = agora;

    // 1) Temperatura -> Kelvin
    float tempC = lerTemperaturaC();
    if (!falhaSensor) ultimaTempC = tempC;
    float Tmed_K = ultimaTempC + 273.15f;

    // 2) Monitoramento
    Monitoramento m = lerMonitoramento();
    ultimaCorrente = m.corrente_A;
    ultimaPotencia = m.potencia_W;
    ultimaVr8      = m.v_r8;

    // 3) Lei de controle
    if (falhaSensor || Tmed_K > TEMP_MAX_K) {
      u_saida = 0.0f;
      controladorSemeado = false;             // re-semeia quando normalizar
      dac.setVoltage(0, false);
    }
    else if (modoOcioso) {
      // OCIOSO: nao controla nada. Saida em zero e o firmware so acompanha a
      // temperatura da camara. Os filtros continuam rodando e a referencia fica
      // colada na medida, para que o 'A' parta exatamente de onde a peca esta.
      u_saida    = 0.0f;
      Tref_usada = Tmed_K;
      Tref_f     = Tmed_K;
      T_filt    += (dt / (tau_Tf + dt)) * (Tmed_K - T_filt);
      controladorSemeado = false;
      dbg.Tref = Tmed_K;  dbg.Tref_f = Tmed_K;  dbg.T_filt = T_filt;
      dbg.V0 = temperaturaParaTensao(Tmed_K);
      dbg.Vsched = temperaturaParaTensao(T_filt);
      dbg.Kp = 0.0f;  dbg.Ki = 0.0f;  dbg.Kd = 0.0f;
      dbg.erro = 0.0f; dbg.P = 0.0f; dbg.I = 0.0f; dbg.D = 0.0f;
      dbg.u_pid = 0.0f; dbg.u_unsat = 0.0f; dbg.u_sat = 0.0f;
      dbg.integral = 0.0f; dbg.saturou = false;
      dac.setVoltage(0, false);
    }
    else if (modoAutomatico) {
      if (!controladorSemeado) semearControlador(Tmed_K);   // partida suave
      u_saida = calculaControle(Tmed_K, dt);
      dac.setVoltage(tensaoParaDAC(u_saida), false);
    }
    else {                                     // manual (malha aberta)
      u_saida = saidaManual;
      // Mantem o bloco de depuracao coerente: em manual nao ha PID, e sem isto
      // o CSV repetiria os ultimos valores calculados em automatico, que nao
      // descrevem o que esta acontecendo.
      dbg.Tref = Tmed_K;  dbg.Tref_f = Tmed_K;  dbg.T_filt = T_filt;
      dbg.V0 = 0.0f;      dbg.Vsched = temperaturaParaTensao(T_filt);
      dbg.erro = 0.0f;    dbg.P = 0.0f;  dbg.I = 0.0f;  dbg.D = 0.0f;
      dbg.u_pid = 0.0f;   dbg.u_unsat = u_saida;  dbg.u_sat = u_saida;
      dbg.saturou = false;
      dac.setVoltage(tensaoParaDAC(u_saida), false);
    }

    // 4) Critério de ESTABILIZAÇÃO (informativo — não interfere no controle)
    {
      // (a) Trocou de setpoint (por 'S' ou por 'H')? Uma rampa nova vai começar.
      if (setpoint_K != setpointAnterior) {
        setpointAnterior = setpoint_K;
        rampaTerminou    = false;
      }

      // (b) A rampa ENCOSTOU no setpoint: semeia o filtro lento com a temperatura
      //     atual. 
      if (!rampaTerminou) {
        float dRef = Tref_usada - setpoint_K;
        if (dRef < 0.0f) dRef = -dRef;
        if (dRef < 0.05f) {
          rampaTerminou = true;
          T_estab       = Tmed_K;     // <-- a semeadura
          tDentroFaixa  = 0;
        }
      }

      // Filtro lento, exclusivo do critério: julga a temperatura MÉDIA de regime.
      T_estab += (dt / (tau_Estavel + dt)) * (Tmed_K - T_estab);

      float desvio = T_estab - setpoint_K;
      if (desvio < 0.0f) desvio = -desvio;
      bool dentro = modoAutomatico && !falhaSensor && (desvio <= TOL_ESTAVEL_K);
      if (dentro) {
        if (tDentroFaixa == 0) tDentroFaixa = agora;
        if (!estavel && (agora - tDentroFaixa) >= T_ESTAVEL_MS) {
          estavel = true;
          Serial.print(F("# ESTAVEL em "));      Serial.print(setpoint_K, 1);
          Serial.print(F(" K  (|erro| < "));     Serial.print(TOL_ESTAVEL_K, 1);
          Serial.print(F(" K por "));            Serial.print(T_ESTAVEL_MS / 1000);
          Serial.println(F(" s)"));
        }
      } else {
        if (estavel) Serial.println(F("# saiu da faixa de estabilidade"));
        tDentroFaixa = 0;
        estavel      = false;
      }

      // (c) ACOMODAÇÃO TÉRMICA
      //     e só cai quando o comando de fato estaciona. É o comportamento certo.
      u_rapido += (dt / (tau_uRapido + dt)) * (u_saida - u_rapido);
      u_lento  += (dt / (tau_uLento  + dt)) * (u_saida - u_lento);
      float base = u_lento;  if (base < U_BASE_MIN) base = U_BASE_MIN;
      derivaRel = (u_rapido - u_lento) / base;
      if (derivaRel < 0.0f) derivaRel = -derivaRel;
      bool comandoParado = (derivaRel <= TOL_ACOMODA);

      bool novoAcomodado = estavel && comandoParado;
      if (novoAcomodado && !acomodado) {
        Serial.print(F("# ACOMODADO em "));   Serial.print(setpoint_K, 1);
        Serial.print(F(" K  (temperatura estavel e comando parado: deriva "));
        Serial.print(100.0f * derivaRel, 2);
        Serial.print(F(" % <= "));            Serial.print(100.0f * TOL_ACOMODA, 2);
        Serial.println(F(" %)"));
      } else if (!novoAcomodado && acomodado) {
        Serial.println(F("# saiu da acomodacao (comando voltou a derivar ou a temperatura saiu da faixa)"));
      }
      acomodado = novoAcomodado;
    }

    cicloNovo = true;          // há resultado novo para a telemetria gravar
  }

  // ---- Telemetria periódica (reutiliza as últimas leituras) ----
  if (cicloNovo && (agora - tTelemetria >= periodoTelemetria)) {
    tTelemetria = agora;
    cicloNovo   = false;
    float Tmed_K    = ultimaTempC + 273.15f;
    uint16_t dacCnt = tensaoParaDAC(u_saida);

    if (verbose) {
      // ---- DEPURAÇÃO: todos os sinais internos do controlador ----
      Serial.print(F("DBG"));
      Serial.print(F(" t="));    Serial.print(agora);
      Serial.print(F(" SP="));   Serial.print(setpoint_K, 1);
      Serial.print(F(" Tref=")); Serial.print(dbg.Tref, 2);
      Serial.print(F(" Treff="));Serial.print(dbg.Tref_f, 2);
      Serial.print(F(" Tmed=")); Serial.print(Tmed_K, 2);
      Serial.print(F(" Tf="));   Serial.print(dbg.T_filt, 2);
      Serial.print(F(" Vsch=")); Serial.print(dbg.Vsched, 2);
      Serial.print(F(" V0="));   Serial.print(dbg.V0, 2);
      Serial.print(F(" Kp="));   Serial.print(dbg.Kp, 3);
      Serial.print(F(" Ki="));   Serial.print(dbg.Ki, 4);
      Serial.print(F(" Kd="));   Serial.print(dbg.Kd, 3);
      Serial.print(F(" e="));    Serial.print(dbg.erro, 2);
      Serial.print(F(" P="));    Serial.print(dbg.P, 2);
      Serial.print(F(" I="));    Serial.print(dbg.I, 2);
      Serial.print(F(" D="));    Serial.print(dbg.D, 2);
      Serial.print(F(" upid=")); Serial.print(dbg.u_pid, 2);
      Serial.print(F(" uuns=")); Serial.print(dbg.u_unsat, 2);
      Serial.print(F(" usat=")); Serial.print(dbg.u_sat, 2);
      Serial.print(F(" integ="));Serial.print(dbg.integral, 2);
      Serial.print(F(" sat="));  Serial.print(dbg.saturou ? 1 : 0);
      Serial.print(F(" dac="));  Serial.print(dacCnt);
      Serial.print(F(" est="));  Serial.print(estavel ? 1 : 0);
      Serial.print(F(" acom=")); Serial.print(acomodado ? 1 : 0);
      Serial.print(F(" der="));  Serial.print(100.0f * derivaRel, 2);
      // Vr8 e a leitura CRUA do shunt. Compare com V_dac = u/HEATER_SLOPE: se Vr8
      // ficar ABAIXO disso num patamar alto, o laco de corrente perdeu compliance
      // (o Darlington chegou na saturacao) e a corrente nao e mais a comandada.
      Serial.print(F(" Vr8="));  Serial.print(ultimaVr8, 5);
      Serial.print(F(" I_A="));  Serial.print(ultimaCorrente, 5);
      Serial.print(F(" P_W="));  Serial.print(ultimaPotencia, 4);
      Serial.println();
    } else {
      // ---- CSV para analise: 14 colunas, uma linha por ciclo de controle ----
      // A ordem das colunas é a mesma do cabeçalho anunciado no setup() e a
      // mesma que a interface usa para nomear as colunas do arquivo.
      Serial.print(agora);                 Serial.print(',');   // t_ms
      Serial.print(setpoint_K, 2);         Serial.print(',');   // setpoint_K
      Serial.print(dbg.Tref, 3);           Serial.print(',');   // Tref_K
      Serial.print(Tmed_K, 2);             Serial.print(',');   // temp_K
      Serial.print(ultimaTempC, 2);        Serial.print(',');   // temp_C
      Serial.print(u_saida, 4);            Serial.print(',');   // u_V
      Serial.print(dbg.V0, 3);             Serial.print(',');   // V0_V
      Serial.print(dacCnt);                Serial.print(',');   // dac
      Serial.print(ultimaCorrente, 5);     Serial.print(',');   // corrente_A
      Serial.print(ultimaPotencia, 4);     Serial.print(',');   // potencia_W
      Serial.print(falhaSensor ? 1 : 0);                           Serial.print(',');  // falha
      Serial.print(modoOcioso ? 0 : (modoAutomatico ? 1 : 2));     Serial.print(',');  // modo
      Serial.print(estavel ? 1 : 0);                               Serial.print(',');  // estavel
      Serial.println(contadorEvento);                                                  // evt
    }
  }
}
