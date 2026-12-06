#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <DHT.h>
#include <Preferences.h>
#include <time.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include "secrets.h"

/*
 * ============================================================================
 * ELENCO VARIABILI E PIN ASSEGNATI (ESP32)
 * ============================================================================
 * - PIN_POMPA          -> GPIO 2   (Rele Pompa 1 / Cisterna 1 -> Cisterna 2 & irrigazione auto terreno)
 * - PIN_LUCE           -> GPIO 4   (Rele Luce crescita)
 * - PIN_VENTOLA        -> GPIO 5   (Rele Ventola ricircolo / anti-surriscaldamento)
 * - PIN_POMPA2         -> GPIO 18  (Rele Pompa 2 Cisterna 1)
 * - PIN_TRIG           -> GPIO 19  (Sensore ultrasuoni 1 - TRIG Cisterna 1)
 * - PIN_ECHO           -> GPIO 21  (Sensore ultrasuoni 1 - ECHO Cisterna 1)
 * - PIN_TRIG2          -> GPIO 22  (Sensore ultrasuoni 2 - TRIG Cisterna 2)
 * - PIN_ECHO2          -> GPIO 23  (Sensore ultrasuoni 2 - ECHO Cisterna 2)
 * - PIN_POMPA_TRAVASO  -> GPIO 25  (Rele Pompa travaso ausiliaria)
 * - PIN_RELE_BATTERIA  -> GPIO 26  (Rele attivazione linea batteria ausiliaria emergenza)
 * - PIN_DHT            -> GPIO 27  (Sensore temperatura e umidita DHT11)
 * - PIN_BATTERIA       -> GPIO 35  (Ingresso ADC1 lettura tensione batteria via partitore)
 * ============================================================================
 */

#define SIMULA_SENSORI    false
#define SIMULA_ULTRASUONI false
#define SIMULA_BATTERIA   false
#define ENABLE_FIREBASE   true

#define DHTPIN  27
#define DHTTYPE DHT11

constexpr int PIN_POMPA         = 2;
constexpr int PIN_LUCE          = 4;
constexpr int PIN_VENTOLA       = 5;
constexpr int PIN_POMPA2        = 18;
constexpr int PIN_TRIG          = 19;
constexpr int PIN_ECHO          = 21;
constexpr int PIN_TRIG2         = 14;
constexpr int PIN_ECHO2         = 33;
constexpr int PIN_POMPA_TRAVASO = 25;
constexpr int PIN_RELE_BATTERIA = 26;
constexpr int PIN_BATTERIA      = 35;

constexpr float PARTITORE_BATTERIA = 2.0f;
constexpr float BATTERIA_MIN_V     = 3.20f;
constexpr float BATTERIA_MAX_V     = 4.20f;
constexpr int   SOGLIA_BAT_BASSA   = 20;
constexpr int   SOGLIA_BAT_CRIT    = 10;

constexpr float DEFAULT_C1_ALT = 50.0f, DEFAULT_C1_MIN = 10.0f, DEFAULT_C1_ALTA = 45.0f, DEFAULT_C1_MAX = 48.0f;
constexpr float DEFAULT_C2_ALT = 50.0f, DEFAULT_C2_MIN = 10.0f, DEFAULT_C2_AVVIO = 20.0f, DEFAULT_C2_MAX = 48.0f;

constexpr uint8_t MAX_COMMUTAZIONI_MIN = 14;
constexpr int     MAX_BOTTONI_EXTRA    = 8;
constexpr int     MAX_SENSORI_EXTRA    = 6;
constexpr byte    DNS_PORT             = 53;

constexpr unsigned long WIFI_TENTATIVO_MS = 15000UL;
constexpr unsigned long WIFI_RIAVVIO_MS   = 120000UL;
constexpr unsigned long FIREBASE_SYNC_MS  = 4500UL;
constexpr unsigned long FIREBASE_TOKEN_MS = 50UL * 60UL * 1000UL;
constexpr unsigned long CONTROLLO_MS      = 2000UL;

struct BottoneExtra {
  bool attivo;
  char nome[32];
  int  pin;
  bool stato;
  bool guastoPin;
};

struct SensoreExtra {
  bool attivo;
  char nome[32];
  int  pin;
  char tipo[8];
  int  minRaw;
  int  maxRaw;
  int  ultimoPct;
  bool guastoLettura;
};

DHT dht(DHTPIN, DHTTYPE);
Preferences prefs;
WebServer server(80);
DNSServer dnsServer;

char wifiSsid[33] = "";
char wifiPass[65] = "";
bool riconnessioneWifiRichiesta = false;
bool apAttivo = false;
const char* ntpServer1 = "pool.ntp.org";
const char* ntpServer2 = "time.google.com";
const char* fusoOrarioTZ = "CET-1CEST,M3.5.0,M10.5.0/3";
unsigned long ultimoWifiOkMs = 0, ultimoTentativoWifiMs = 0, ultimoSyncNtpMs = 0;

float tensioneCutoffBatteriaV = 3.25f, tensioneBatteriaV = 0.0f;
int   percentualeBatteria = 0;
bool  batteriaAusiliariaOn = false, allarmeBatteriaBassa = false, allarmeBatteriaCrit = false;
bool  cutoffBatteriaAttivo = false, anomaliaTensioneBat = false, autoBatteriaSuGuasto = true;

float sogliaSurriscaldamentoC = 40.0f;
bool  allarmeSurriscaldamento = false, anomaliaSensoreClima = false;
bool  anomaliaUltrasuoni1 = false, anomaliaUltrasuoni2 = false, bloccoCicloRapidoUscite = false;
uint8_t       contatoreCommutazioni = 0;
unsigned long finestaCommutazioniMs = 0;

float sogliaTempVentolaC = 28.0f, sogliaHumVentolaPct = 75.0f;
bool  irrigazioneSoilAuto = false, primaLetturaSoilFatta = false;
bool  inIrrigazioneSoilAttiva = false, inAttesaRiletturaPostPompa = false, inPausaSoilDopoTarget = false;
float sogliaSoilTargetPct = 60.0f, pausaSoilOre = 4.0f, intervalloLetturaSoilMin = 50.0f, durataPompaSoilMin = 2.0f;
unsigned long ultimoControlloSoilMs = 0, inizioPompaSoilMs = 0, finePausaSoilMs = 0;

constexpr float SOGLIA_UMIDITA_POMPA2_PCT = 25.0f;
int   ultimoUmidita34Pct = 0;
bool  pompa2AutoAttiva = false;
bool  inPausaPompa2 = false;
float durataPompa2Min = 2.0f;
float pausaPompa2Min  = 30.0f;
unsigned long inizioPompa2Ms = 0;
unsigned long finePausaPompa2Ms = 0;
bool anomaliaUmidita34 = false;

bool sospensioneNotteAttiva = false, notteAttivaOra = false, carichiSpentiPerNotte = false;
int  oraInizioNotte = 22, oraFineNotte = 6;

bool gestioneEmergenzaManuale = false, emergenzaStopAttivo = false, bypassSicurezzaManuale = false;

float altezzaCisternaCm = DEFAULT_C1_ALT, sogliaMinimaCm = DEFAULT_C1_MIN, sogliaAltaCm = DEFAULT_C1_ALTA, sogliaMassimaC1Cm = DEFAULT_C1_MAX;
float altezzaCisterna2Cm = DEFAULT_C2_ALT, sogliaMinimaC2Cm = DEFAULT_C2_MIN, sogliaAvvioC2Cm = DEFAULT_C2_AVVIO, sogliaMassimaC2Cm = DEFAULT_C2_MAX;

bool statoPompa = false, statoLuce = false, statoVentola = false, statoPompa2 = false, statoPompaTravaso = false;
bool ventolaAutoAttiva = false, ventolaSpentaManualmente = false, pompaAutoTerrenoAttiva = false;
bool travasoAutomatico = false, pompaSpentaManualmente = false;

float livelloAcquaCm = 0.0f, livelloAcqua2Cm = 0.0f, ultimaTemp = 23.5f, ultimaHum = 62.0f;
int   ultimoSoilPct = 45;
bool  allarmeAcqua = false, allarmeAcqua2 = false, allarmeMaxC1 = false, allarmeMaxC2 = false;

unsigned long ultimoControlloMs = 0;

BottoneExtra bottoniExtra[MAX_BOTTONI_EXTRA];
SensoreExtra sensoriExtra[MAX_SENSORI_EXTRA];

String        firebaseIdToken = "";
unsigned long ultimoFirebaseTokenMs = 0, ultimoFirebaseSyncMs = 0;

void aggiornaBatteriaAusiliaria();
void aggiornaClimaEVentola();
void aggiornaLivelloAcqua();
void aggiornaUmiditaTerreno();
void gestisciIrrigazioneTerreno();
inline bool isPinUscitaValido(int pin) { return pin >= 0 && pin <= 33; }
inline bool isPinAdc1Valido(int pin)  { return pin >= 32 && pin <= 39; }

int leggiMediaAnalogica(int pin, uint8_t campioni = 8) {
  long somma = 0;
  for (uint8_t i = 0; i < campioni; i++) {
    somma += analogRead(pin);
    delayMicroseconds(100);
  }
  return (int)(somma / campioni);
}

bool automazioniConsentite() {
  return !emergenzaStopAttivo && !cutoffBatteriaAttivo &&
         !gestioneEmergenzaManuale && !notteAttivaOra && !bloccoCicloRapidoUscite;
}

void impostaReleUscita(int pin, bool &statoVar, bool nuovoStato) {
  if (!isPinUscitaValido(pin) || statoVar == nuovoStato) return;
  statoVar = nuovoStato;
  digitalWrite(pin, nuovoStato ? LOW : HIGH);

  unsigned long ora = millis();
  if ((ora - finestaCommutazioniMs) > 60000UL) {
    finestaCommutazioniMs = ora;
    contatoreCommutazioni = 0;
  }
  if (++contatoreCommutazioni > MAX_COMMUTAZIONI_MIN && !bypassSicurezzaManuale) {
    bloccoCicloRapidoUscite = true;
  }
}

void fermaPompa1() {
  pompaAutoTerrenoAttiva = false;
  inIrrigazioneSoilAttiva = false;
  impostaReleUscita(PIN_POMPA, statoPompa, false);
}

void spegniUscitePerEmergenza(bool mantieniVentolaCalore = false) {
  fermaPompa1();
  impostaReleUscita(PIN_POMPA2, statoPompa2, false);
  impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, false);
  impostaReleUscita(PIN_LUCE, statoLuce, false);
  if (!mantieniVentolaCalore) {
    impostaReleUscita(PIN_VENTOLA, statoVentola, false);
    ventolaAutoAttiva = false;
  }
  for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
    if (bottoniExtra[i].attivo && isPinUscitaValido(bottoniExtra[i].pin)) {
      impostaReleUscita(bottoniExtra[i].pin, bottoniExtra[i].stato, false);
    }
  }
}

void impostaLineaBatteria(bool accesa) {
  batteriaAusiliariaOn = accesa;
  digitalWrite(PIN_RELE_BATTERIA, accesa ? HIGH : LOW);
}

void resetTuttiGuasti() {
  bloccoCicloRapidoUscite = false;
  cutoffBatteriaAttivo = false;
  contatoreCommutazioni = 0;
  anomaliaSensoreClima = anomaliaUltrasuoni1 = anomaliaUltrasuoni2 = anomaliaTensioneBat = false;
  ventolaSpentaManualmente = false;
  for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) bottoniExtra[i].guastoPin = false;
  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) sensoriExtra[i].guastoLettura = false;
}

template <typename T>
void compattaArray(T* arr, int n) {
  int w = 0;
  for (int r = 0; r < n; r++) {
    if (arr[r].attivo) {
      if (w != r) { arr[w] = arr[r]; arr[r].attivo = false; }
      w++;
    }
  }
}

void caricaWifiNvs() {
  prefs.begin("serra_wifi", true);
  String s = prefs.getString("ssid", SECRET_DEFAULT_SSID);
  String p = prefs.getString("pass", SECRET_DEFAULT_PASS);
  prefs.end();
  if (s.isEmpty()) s = SECRET_DEFAULT_SSID;
  s.substring(0, 32).toCharArray(wifiSsid, sizeof(wifiSsid));
  p.substring(0, 64).toCharArray(wifiPass, sizeof(wifiPass));
}

void salvaWifiNvs(const String &nuovoSsid, const String &nuovaPass) {
  prefs.begin("serra_wifi", false);
  prefs.putString("ssid", nuovoSsid);
  prefs.putString("pass", nuovaPass);
  prefs.end();
  nuovoSsid.substring(0, 32).toCharArray(wifiSsid, sizeof(wifiSsid));
  nuovaPass.substring(0, 64).toCharArray(wifiPass, sizeof(wifiPass));
}

void avviaAccessPointRecupero() {
  if (apAttivo) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(SECRET_AP_SSID, SECRET_AP_PASS);
  delay(120);
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  apAttivo = true;
}

void spegniAccessPointRecupero() {
  if (!apAttivo) return;
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apAttivo = false;
}

void avviaConnessioneWifi() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(wifiSsid, wifiPass);
  unsigned long startWifi = millis();
  while (WiFi.status() != WL_CONNECTED && ((millis() - startWifi) < WIFI_TENTATIVO_MS)) {
    if (apAttivo) dnsServer.processNextRequest();
    server.handleClient();
    yield();
  }
  ultimoTentativoWifiMs = ultimoWifiOkMs = millis();
  if (WiFi.status() == WL_CONNECTED) spegniAccessPointRecupero();
  else avviaAccessPointRecupero();
}

void gestisciWatchdogWifi() {
  unsigned long ora = millis();
  if (WiFi.status() == WL_CONNECTED) {
    ultimoWifiOkMs = ora;
    if (apAttivo) spegniAccessPointRecupero();
    return;
  }
  if (!apAttivo) { avviaAccessPointRecupero(); ultimoWifiOkMs = ora; }
  if ((ora - ultimoTentativoWifiMs) >= WIFI_TENTATIVO_MS) {
    ultimoTentativoWifiMs = ora;
    WiFi.disconnect();
    WiFi.begin(wifiSsid, wifiPass);
  }
  if (!apAttivo && ((ora - ultimoWifiOkMs) >= WIFI_RIAVVIO_MS)) {
    spegniUscitePerEmergenza(false);
    delay(100);
    ESP.restart();
  }
}

String getHostBaseUrl() {
  if (WiFi.status() == WL_CONNECTED) return "http://" + WiFi.localIP().toString();
  if (apAttivo) return "http://" + WiFi.softAPIP().toString();
  return "http://192.168.4.1";
}

void sincronizzaOraNtp() {
  configTzTime(fusoOrarioTZ, ntpServer1, ntpServer2);
  struct tm ti;
  if (getLocalTime(&ti, 3500)) ultimoSyncNtpMs = millis();
}

String getDataOraFormattata() {
  struct tm ti;
  if (!getLocalTime(&ti, 30)) return apAttivo ? "Offline / AP" : "Sync NTP...";
  char buf[20];
  snprintf(buf, sizeof(buf), "%02d/%02d/%04d %02d:%02d", ti.tm_mday, ti.tm_mon + 1, ti.tm_year + 1900, ti.tm_hour, ti.tm_min);
  return String(buf);
}

void aggiornaStatoNotte() {
  struct tm ti;
  if (!sospensioneNotteAttiva || gestioneEmergenzaManuale || !getLocalTime(&ti, 30)) {
    notteAttivaOra = carichiSpentiPerNotte = false;
    return;
  }
  int h = ti.tm_hour;
  notteAttivaOra = (oraInizioNotte == oraFineNotte) ? true :
    ((oraInizioNotte < oraFineNotte) ? (h >= oraInizioNotte && h < oraFineNotte) : (h >= oraInizioNotte || h < oraFineNotte));

  if (notteAttivaOra && !carichiSpentiPerNotte) {
    spegniUscitePerEmergenza(allarmeSurriscaldamento && !cutoffBatteriaAttivo);
    carichiSpentiPerNotte = true;
  } else if (!notteAttivaOra) {
    carichiSpentiPerNotte = false;
  }
}

void caricaConfigNvs() {
  prefs.begin("serra_cfg", true);
  sogliaTempVentolaC      = prefs.getFloat("sogliaTemp", 28.0f);
  sogliaHumVentolaPct     = prefs.getFloat("sogliaHum", 75.0f);
  sogliaSurriscaldamentoC = prefs.getFloat("maxTempC", 40.0f);
  tensioneCutoffBatteriaV = prefs.getFloat("batCutV", 3.25f);
  irrigazioneSoilAuto     = prefs.getBool("soilAuto", false);
  sogliaSoilTargetPct     = prefs.getFloat("soilTarget", 60.0f);
  pausaSoilOre            = prefs.getFloat("soilPausaOre", 4.0f);
  intervalloLetturaSoilMin = prefs.getFloat("soilIntMin", 50.0f);
  durataPompaSoilMin      = prefs.getFloat("soilDurMin", 2.0f);
  sospensioneNotteAttiva  = prefs.getBool("notteAuto", false);
  oraInizioNotte          = constrain(prefs.getInt("notteInizio", 22), 0, 23);
  oraFineNotte            = constrain(prefs.getInt("notteFine", 6), 0, 23);
  gestioneEmergenzaManuale = prefs.getBool("emergMan", false);
  bypassSicurezzaManuale = prefs.getBool("emergByp", false);
  batteriaAusiliariaOn    = prefs.getBool("batAusOn", false);
  autoBatteriaSuGuasto    = prefs.getBool("autoBatG", true);
  altezzaCisternaCm       = prefs.getFloat("c1Alt", DEFAULT_C1_ALT);
  sogliaMinimaCm          = prefs.getFloat("c1Min", DEFAULT_C1_MIN);
  sogliaAltaCm            = prefs.getFloat("c1Alta", DEFAULT_C1_ALTA);
  sogliaMassimaC1Cm       = prefs.getFloat("c1Max", DEFAULT_C1_MAX);
  altezzaCisterna2Cm      = prefs.getFloat("c2Alt", DEFAULT_C2_ALT);
  sogliaMinimaC2Cm        = prefs.getFloat("c2Min", DEFAULT_C2_MIN);
  sogliaAvvioC2Cm         = prefs.getFloat("c2Avvio", DEFAULT_C2_AVVIO);
  sogliaMassimaC2Cm       = prefs.getFloat("c2Max", DEFAULT_C2_MAX);
  durataPompa2Min = prefs.getFloat("p2DurMin", 2.0f);
  pausaPompa2Min  = prefs.getFloat("p2PausaMin", 30.0f);
  prefs.end();
}

void salvaConfigNvs() {
  prefs.begin("serra_cfg", false);
  prefs.putFloat("sogliaTemp", sogliaTempVentolaC);
  prefs.putFloat("sogliaHum", sogliaHumVentolaPct);
  prefs.putFloat("maxTempC", sogliaSurriscaldamentoC);
  prefs.putFloat("batCutV", tensioneCutoffBatteriaV);
  prefs.putBool("soilAuto", irrigazioneSoilAuto);
  prefs.putFloat("soilTarget", sogliaSoilTargetPct);
  prefs.putFloat("soilPausaOre", pausaSoilOre);
  prefs.putFloat("soilIntMin", intervalloLetturaSoilMin);
  prefs.putFloat("soilDurMin", durataPompaSoilMin);
  prefs.putBool("notteAuto", sospensioneNotteAttiva);
  prefs.putInt("notteInizio", oraInizioNotte);
  prefs.putInt("notteFine", oraFineNotte);
  prefs.putBool("emergMan", gestioneEmergenzaManuale);
  prefs.putBool("emergByp", bypassSicurezzaManuale);
  prefs.putBool("batAusOn", batteriaAusiliariaOn);
  prefs.putBool("autoBatG", autoBatteriaSuGuasto);
  prefs.putFloat("c1Alt", altezzaCisternaCm);
  prefs.putFloat("c1Min", sogliaMinimaCm);
  prefs.putFloat("c1Alta", sogliaAltaCm);
  prefs.putFloat("c1Max", sogliaMassimaC1Cm);
  prefs.putFloat("c2Alt", altezzaCisterna2Cm);
  prefs.putFloat("c2Min", sogliaMinimaC2Cm);
  prefs.putFloat("c2Avvio", sogliaAvvioC2Cm);
  prefs.putFloat("c2Max", sogliaMassimaC2Cm);
  prefs.putFloat("p2DurMin", durataPompa2Min);
  prefs.putFloat("p2PausaMin", pausaPompa2Min);

  prefs.end();
}

void configuraPinSensoreExtra(int pin, const char* tipo) {
  if (pin < 0 || pin > 39) return;
  pinMode(pin, INPUT);
  if (strcmp(tipo, "dig") != 0 && isPinAdc1Valido(pin)) {
    analogSetPinAttenuation(pin, ADC_11db);
  }
}

void salvaBottoniNvs() {
  prefs.begin("serra_btn", false);
  for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
    prefs.putBool(("att" + String(i)).c_str(), bottoniExtra[i].attivo);
    prefs.putString(("nom" + String(i)).c_str(), bottoniExtra[i].nome);
    prefs.putInt(("pin" + String(i)).c_str(), bottoniExtra[i].pin);
  }
  prefs.end();
}

void caricaBottoniPersonalizzati() {
  prefs.begin("serra_btn", true);
  for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
    bottoniExtra[i].attivo = prefs.getBool(("att" + String(i)).c_str(), false);
    prefs.getString(("nom" + String(i)).c_str(), "").toCharArray(bottoniExtra[i].nome, sizeof(bottoniExtra[i].nome));
    bottoniExtra[i].pin = prefs.getInt(("pin" + String(i)).c_str(), -1);
    bottoniExtra[i].stato = bottoniExtra[i].guastoPin = false;
    if (bottoniExtra[i].attivo && isPinUscitaValido(bottoniExtra[i].pin)) {
      pinMode(bottoniExtra[i].pin, OUTPUT);
      digitalWrite(bottoniExtra[i].pin, HIGH);
    }
  }
  prefs.end();
}

void salvaSensoriNvs() {
  prefs.begin("serra_sns", false);
  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
    prefs.putBool(("att" + String(i)).c_str(), sensoriExtra[i].attivo);
    prefs.putString(("nom" + String(i)).c_str(), sensoriExtra[i].nome);
    prefs.putInt(("pin" + String(i)).c_str(), sensoriExtra[i].pin);
    prefs.putString(("tip" + String(i)).c_str(), sensoriExtra[i].tipo);
    prefs.putInt(("min" + String(i)).c_str(), sensoriExtra[i].minRaw);
    prefs.putInt(("max" + String(i)).c_str(), sensoriExtra[i].maxRaw);
  }
  prefs.end();
}

void caricaSensoriPersonalizzati() {
  prefs.begin("serra_sns", true);
  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
    sensoriExtra[i].attivo = prefs.getBool(("att" + String(i)).c_str(), false);
    prefs.getString(("nom" + String(i)).c_str(), "").toCharArray(sensoriExtra[i].nome, sizeof(sensoriExtra[i].nome));
    sensoriExtra[i].pin = prefs.getInt(("pin" + String(i)).c_str(), -1);
    prefs.getString(("tip" + String(i)).c_str(), "pct").toCharArray(sensoriExtra[i].tipo, sizeof(sensoriExtra[i].tipo));
    sensoriExtra[i].minRaw = prefs.getInt(("min" + String(i)).c_str(), 0);
    sensoriExtra[i].maxRaw = prefs.getInt(("max" + String(i)).c_str(), 4095);
    sensoriExtra[i].ultimoPct = 0;
    sensoriExtra[i].guastoLettura = false;
    if (sensoriExtra[i].attivo) configuraPinSensoreExtra(sensoriExtra[i].pin, sensoriExtra[i].tipo);
  }
  prefs.end();
}

int calcolaPercentualeCalibrata(int rawVal, int minRaw, int maxRaw) {
  return (maxRaw == minRaw) ? 0 : (int)constrain(map(rawVal, minRaw, maxRaw, 0, 100), 0L, 100L);
}

String leggiValoreSensoreExtraFormattato(SensoreExtra &sns) {
  if (sns.pin < 0 || sns.pin > 39) { sns.guastoLettura = true; return "--"; }
  if (strcmp(sns.tipo, "dig") == 0) {
    sns.guastoLettura = false;
    return digitalRead(sns.pin) == HIGH ? "ON (1)" : "OFF (0)";
  }
  int rawVal = leggiMediaAnalogica(sns.pin, 4);
  sns.guastoLettura = (rawVal <= 2 || rawVal >= 4093);
  if (strcmp(sns.tipo, "raw") == 0) return String(rawVal);
  sns.ultimoPct = calcolaPercentualeCalibrata(rawVal, sns.minRaw, sns.maxRaw);
  return String(sns.ultimoPct) + " %";
}

void aggiornaUmiditaTerreno() {
  if (SIMULA_SENSORI) { ultimoSoilPct = 45 + random(-2, 3); return; }
  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
    if (sensoriExtra[i].attivo && strcmp(sensoriExtra[i].tipo, "pct") == 0 && isPinAdc1Valido(sensoriExtra[i].pin)) {
      int rawVal = leggiMediaAnalogica(sensoriExtra[i].pin, 4);
      sensoriExtra[i].guastoLettura = (rawVal <= 2 || rawVal >= 4093);
      ultimoSoilPct = sensoriExtra[i].ultimoPct = calcolaPercentualeCalibrata(rawVal, sensoriExtra[i].minRaw, sensoriExtra[i].maxRaw);
      return;
    }
  }
}
int aggiornaUmiditaGpio34() {
  if (SIMULA_SENSORI) {
    anomaliaUmidita34 = false;
    return ultimoUmidita34Pct;
  }

  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
    if (sensoriExtra[i].attivo && sensoriExtra[i].pin == 34 && strcmp(sensoriExtra[i].tipo, "pct") == 0) {
      int rawVal = leggiMediaAnalogica(34, 4);
      bool guasto = (rawVal <= 2 || rawVal >= 4093);
      sensoriExtra[i].guastoLettura = guasto;
      anomaliaUmidita34 = guasto;
      if (guasto) return ultimoUmidita34Pct;
      int pct = calcolaPercentualeCalibrata(rawVal, sensoriExtra[i].minRaw, sensoriExtra[i].maxRaw);
      sensoriExtra[i].ultimoPct = pct;
      ultimoUmidita34Pct = pct;
      return ultimoUmidita34Pct;
    }
  }

  int rawFallback = leggiMediaAnalogica(34, 4);
  anomaliaUmidita34 = (rawFallback <= 2 || rawFallback >= 4093);
  if (anomaliaUmidita34) return ultimoUmidita34Pct;
  ultimoUmidita34Pct = calcolaPercentualeCalibrata(rawFallback, 4095, 1500);
  return ultimoUmidita34Pct;
}

unsigned long getDurataPompa2Ms() {
  return (unsigned long)(max(0.1f, durataPompa2Min) * 60000.0f);
}

unsigned long getPausaPompa2Ms() {
  return (unsigned long)(max(0.5f, pausaPompa2Min) * 60000.0f);
}

unsigned long getPompa2ResiduaSec() {
  unsigned long adesso = millis();
  if (pompa2AutoAttiva && statoPompa2) {
    unsigned long fine = inizioPompa2Ms + getDurataPompa2Ms();
    return (adesso >= fine) ? 0UL : (fine - adesso) / 1000UL;
  }
  if (inPausaPompa2) {
    return (adesso >= finePausaPompa2Ms) ? 0UL : (finePausaPompa2Ms - adesso) / 1000UL;
  }
  return 0UL;
}

void gestisciPompa2Umidita34() {
  unsigned long adesso = millis();
  int umid34 = aggiornaUmiditaGpio34();

  if (anomaliaUmidita34 && !bypassSicurezzaManuale) {
    if (pompa2AutoAttiva || statoPompa2) {
      pompa2AutoAttiva = false;
      impostaReleUscita(PIN_POMPA2, statoPompa2, false);
    }
    return;
  }

  // Consente l'avvio se la Cisterna 2 ha almeno sogliaMinimaC2Cm (10 cm) d'acqua
  bool cisterna2SottoMinimo = (livelloAcqua2Cm < sogliaMinimaC2Cm) || allarmeAcqua2;

  if (!automazioniConsentite() || (cisterna2SottoMinimo && !bypassSicurezzaManuale)) {
    if (pompa2AutoAttiva) {
      pompa2AutoAttiva = false;
      impostaReleUscita(PIN_POMPA2, statoPompa2, false);
    }
    return;
  }

  if (pompa2AutoAttiva) {
    if (!statoPompa2 || (adesso - inizioPompa2Ms) >= getDurataPompa2Ms()) {
      pompa2AutoAttiva = false;
      impostaReleUscita(PIN_POMPA2, statoPompa2, false);
      inPausaPompa2 = true;
      finePausaPompa2Ms = adesso + getPausaPompa2Ms();
    }
    return;
  }

  if (inPausaPompa2) {
    if ((adesso - finePausaPompa2Ms) < 0x80000000UL && adesso >= finePausaPompa2Ms) {
      inPausaPompa2 = false;
    } else {
      return;
    }
  }

  if (!statoPompa2 && (float)umid34 < SOGLIA_UMIDITA_POMPA2_PCT) {
    pompa2AutoAttiva = true;
    inPausaPompa2 = false;
    inizioPompa2Ms = adesso;
    impostaReleUscita(PIN_POMPA2, statoPompa2, true);
  }
}

void aggiornaBatteriaAusiliaria() {
  if (SIMULA_BATTERIA) {
    tensioneBatteriaV = 3.92f; percentualeBatteria = 72;
    allarmeBatteriaBassa = allarmeBatteriaCrit = cutoffBatteriaAttivo = anomaliaTensioneBat = false;
    return;
  }
  int mediaRaw = leggiMediaAnalogica(PIN_BATTERIA);
  tensioneBatteriaV = ((mediaRaw / 4095.0f) * 3.3f) * PARTITORE_BATTERIA;
  anomaliaTensioneBat = (tensioneBatteriaV < 0.20f || tensioneBatteriaV > 6.50f);
  percentualeBatteria = constrain((int)round(((tensioneBatteriaV - BATTERIA_MIN_V) / (BATTERIA_MAX_V - BATTERIA_MIN_V)) * 100.0f), 0, 100);
  allarmeBatteriaBassa = (!anomaliaTensioneBat && percentualeBatteria <= SOGLIA_BAT_BASSA);
  allarmeBatteriaCrit  = (!anomaliaTensioneBat && percentualeBatteria <= SOGLIA_BAT_CRIT);

  bool sottoCutoff = (!anomaliaTensioneBat && tensioneBatteriaV <= tensioneCutoffBatteriaV);
  if (sottoCutoff && !bypassSicurezzaManuale) {
    cutoffBatteriaAttivo = true;
    spegniUscitePerEmergenza(false);
    impostaLineaBatteria(false);
    return;
  }
  if (!sottoCutoff && tensioneBatteriaV > (tensioneCutoffBatteriaV + 0.15f)) cutoffBatteriaAttivo = false;

  if (autoBatteriaSuGuasto && !emergenzaStopAttivo && !cutoffBatteriaAttivo &&
      (allarmeBatteriaBassa || allarmeSurriscaldamento) && !batteriaAusiliariaOn) {
    impostaLineaBatteria(true);
  }
  if (allarmeBatteriaCrit && !bypassSicurezzaManuale) impostaReleUscita(PIN_LUCE, statoLuce, false);
}

unsigned long getDurataPompaSoilMs()     { return (unsigned long)(max(0.5f, durataPompaSoilMin) * 60000.0f); }
unsigned long getIntervalloLetturaSoilMs() { return (unsigned long)(max(1.0f, intervalloLetturaSoilMin) * 60000.0f); }

unsigned long getPausaSoilResiduaSec() {
  if (!irrigazioneSoilAuto || !inPausaSoilDopoTarget) return 0UL;
  unsigned long adesso = millis();
  return (adesso >= finePausaSoilMs) ? 0UL : (finePausaSoilMs - adesso) / 1000UL;
}

unsigned long getPompaSoilResiduaSec() {
  if (!irrigazioneSoilAuto || !inIrrigazioneSoilAttiva) return 0UL;
  unsigned long adesso = millis(), finePompa = inizioPompaSoilMs + getDurataPompaSoilMs();
  return (adesso >= finePompa) ? 0UL : (finePompa - adesso) / 1000UL;
}

unsigned long getCheckSoilResiduaSec() {
  if (!irrigazioneSoilAuto || inIrrigazioneSoilAttiva || inPausaSoilDopoTarget || !primaLetturaSoilFatta) return 0UL;
  unsigned long adesso = millis(), prossimoCheck = ultimoControlloSoilMs + getIntervalloLetturaSoilMs();
  return (prossimoCheck <= adesso) ? 0UL : (prossimoCheck - adesso) / 1000UL;
}

void gestisciIrrigazioneTerreno() {
  unsigned long adesso = millis();
  if (!automazioniConsentite() || !irrigazioneSoilAuto || allarmeMaxC2) {
    if (pompaAutoTerrenoAttiva || inIrrigazioneSoilAttiva) fermaPompa1();
    inAttesaRiletturaPostPompa = false;
    if (!irrigazioneSoilAuto) inPausaSoilDopoTarget = false;
    return;
  }

  if (inIrrigazioneSoilAttiva) {
    if (allarmeAcqua || (adesso - inizioPompaSoilMs) >= getDurataPompaSoilMs()) {
      fermaPompa1();
      inAttesaRiletturaPostPompa = true;
    }
    return;
  }

  if (inAttesaRiletturaPostPompa) {
    aggiornaUmiditaTerreno();
    ultimoControlloSoilMs = adesso;
    primaLetturaSoilFatta = inPausaSoilDopoTarget = true;
    inAttesaRiletturaPostPompa = false;
    finePausaSoilMs = adesso + (unsigned long)(pausaSoilOre * 3600000.0f);
    return;
  }

  if (inPausaSoilDopoTarget) {
    if ((adesso - finePausaSoilMs) >= 0x80000000UL || adesso < finePausaSoilMs) return;
    inPausaSoilDopoTarget = false;
    aggiornaUmiditaTerreno();
    ultimoControlloSoilMs = adesso;
    primaLetturaSoilFatta = true;
  } else if (!primaLetturaSoilFatta || (adesso - ultimoControlloSoilMs) >= getIntervalloLetturaSoilMs()) {
    primaLetturaSoilFatta = true;
    ultimoControlloSoilMs = adesso;
    aggiornaUmiditaTerreno();
  } else {
    return;
  }

  if ((float)ultimoSoilPct < sogliaSoilTargetPct && !statoPompa && !allarmeAcqua) {
    pompaAutoTerrenoAttiva = inIrrigazioneSoilAttiva = true;
    inizioPompaSoilMs = adesso;
    impostaReleUscita(PIN_POMPA, statoPompa, true);
  }
}

void aggiornaClimaEVentola() {
  if (SIMULA_SENSORI) {
    ultimaTemp = 23.5f + (random(-10, 11) / 10.0f);
    ultimaHum  = 62.0f + (random(-20, 21) / 10.0f);
    anomaliaSensoreClima = false;
  } else {
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (isnan(t) || isnan(h) || t < -20.0f || t > 85.0f) anomaliaSensoreClima = true;
    else { anomaliaSensoreClima = false; ultimaTemp = t; ultimaHum = h; }
  }

  allarmeSurriscaldamento = (!anomaliaSensoreClima && ultimaTemp >= sogliaSurriscaldamentoC);
  if (allarmeSurriscaldamento && !emergenzaStopAttivo) {
    impostaReleUscita(PIN_LUCE, statoLuce, false);
    if (!cutoffBatteriaAttivo && !bypassSicurezzaManuale) {
      ventolaAutoAttiva = true;
      ventolaSpentaManualmente = false;
      impostaReleUscita(PIN_VENTOLA, statoVentola, true);
    }
    return;
  }

  if (emergenzaStopAttivo || cutoffBatteriaAttivo || gestioneEmergenzaManuale) return;
  if (notteAttivaOra) {
    if (statoVentola) { ventolaAutoAttiva = false; impostaReleUscita(PIN_VENTOLA, statoVentola, false); }
    return;
  }

  bool supera = (ultimaTemp > sogliaTempVentolaC) || (ultimaHum > sogliaHumVentolaPct);
  bool sotto  = (ultimaTemp <= sogliaTempVentolaC - 1.5f) && (ultimaHum <= sogliaHumVentolaPct - 5.0f);
  if (sotto) ventolaSpentaManualmente = false;

  if (supera && !ventolaSpentaManualmente && !statoVentola && !bloccoCicloRapidoUscite) {
    ventolaAutoAttiva = true;
    impostaReleUscita(PIN_VENTOLA, statoVentola, true);
  } else if (ventolaAutoAttiva && sotto) {
    ventolaAutoAttiva = false;
    impostaReleUscita(PIN_VENTOLA, statoVentola, false);
  }
}

float leggiDistanzaCm(int trigPin, int echoPin, bool &guasto) {
  digitalWrite(trigPin, LOW); delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long durata = pulseIn(echoPin, HIGH, 25000);
  if (durata <= 0) { guasto = true; return -1.0f; }
  float cm = (durata * 0.0343f) / 2.0f;
  float portataMax = max(300.0f, max(altezzaCisternaCm, altezzaCisterna2Cm) + 20.0f);
  guasto = (cm < 1.5f || cm > portataMax);
  return cm;
}

void aggiornaLivelloAcqua() {
  if (SIMULA_ULTRASUONI) { livelloAcqua2Cm = 28.0f; anomaliaUltrasuoni2 = false; }
  else {
    float d2 = leggiDistanzaCm(PIN_TRIG2, PIN_ECHO2, anomaliaUltrasuoni2);
    if (d2 >= 0.0f) livelloAcqua2Cm = constrain(altezzaCisterna2Cm - d2, 0.0f, altezzaCisterna2Cm);
  }
  if (livelloAcqua2Cm >= sogliaMassimaC2Cm) allarmeMaxC2 = true;
  else if (livelloAcqua2Cm <= max(0.0f, sogliaMassimaC2Cm - 1.0f)) allarmeMaxC2 = false;
  allarmeAcqua2 = (livelloAcqua2Cm <= sogliaMinimaC2Cm);

  if (allarmeAcqua2 && statoPompaTravaso && !bypassSicurezzaManuale) {
    impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, false);
  }
  if (automazioniConsentite() && travasoAutomatico && !allarmeAcqua2) {
    if (livelloAcqua2Cm >= sogliaAvvioC2Cm && !statoPompaTravaso) impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, true);
    else if (statoPompaTravaso && livelloAcqua2Cm <= sogliaMinimaC2Cm) impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, false);
  }

  if (SIMULA_ULTRASUONI) { livelloAcquaCm = 8.5f; anomaliaUltrasuoni1 = false; }
  else {
    float d1 = leggiDistanzaCm(PIN_TRIG, PIN_ECHO, anomaliaUltrasuoni1);
    if (d1 >= 0.0f) livelloAcquaCm = constrain(altezzaCisternaCm - d1, 0.0f, altezzaCisternaCm);
  }
  if (livelloAcquaCm <= sogliaMinimaCm) allarmeAcqua = true;
  else if (livelloAcquaCm >= sogliaMinimaCm + 1.0f) allarmeAcqua = false;
  allarmeMaxC1 = (livelloAcquaCm >= sogliaMassimaC1Cm);
  if (livelloAcquaCm < sogliaAltaCm - 1.0f) pompaSpentaManualmente = false;

   gestisciPompa2Umidita34();
  if ((allarmeAcqua || allarmeMaxC2) && !bypassSicurezzaManuale) {
    if (statoPompa) fermaPompa1();
  }

  if (allarmeAcqua2 && statoPompa2 && !bypassSicurezzaManuale) {
    impostaReleUscita(PIN_POMPA2, statoPompa2, false);
  }


  if (automazioniConsentite() && !allarmeMaxC2 && !allarmeAcqua &&
      !pompaSpentaManualmente && livelloAcquaCm >= sogliaAltaCm && !statoPompa) {
    impostaReleUscita(PIN_POMPA, statoPompa, true);
  }

  gestisciIrrigazioneTerreno();
}
String esc(const char* s) {
  String o;
  for (size_t i = 0; s[i]; i++) {
    if (s[i] == '"' || s[i] == '\\') o += '\\';
    if (s[i] >= 32) o += s[i];
  }
  return o;
}

String creaJsonStato() {
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : (apAttivo ? WiFi.softAPIP().toString() : "Disconnesso");
  String j = "{";
  j += "\"dataOra\":\"" + esc(getDataOraFormattata().c_str()) + "\",";
  j += "\"wifiSsid\":\"" + esc(wifiSsid) + "\",\"wifiIp\":\"" + esc(ipStr.c_str()) + "\",";
  j += "\"apAttivo\":" + String(apAttivo ? "true" : "false") + ",";
  j += "\"batPct\":" + String(percentualeBatteria) + ",\"batVolt\":" + String(tensioneBatteriaV, 2) + ",";
  j += "\"tensioneCutoff\":" + String(tensioneCutoffBatteriaV, 2) + ",";
  j += "\"cutoffBatteria\":" + String(cutoffBatteriaAttivo ? "true" : "false") + ",";
  j += "\"batAusiliaria\":" + String(batteriaAusiliariaOn ? "true" : "false") + ",";
  j += "\"allarmeBatBassa\":" + String(allarmeBatteriaBassa ? "true" : "false") + ",";
  j += "\"autoBatGuasto\":" + String(autoBatteriaSuGuasto ? "true" : "false") + ",";
  j += "\"anomaliaBat\":" + String(anomaliaTensioneBat ? "true" : "false") + ",";
  j += "\"anomaliaClima\":" + String(anomaliaSensoreClima ? "true" : "false") + ",";
  j += "\"anomaliaUs1\":" + String(anomaliaUltrasuoni1 ? "true" : "false") + ",";
  j += "\"anomaliaUs2\":" + String(anomaliaUltrasuoni2 ? "true" : "false") + ",";
  j += "\"bloccoCiclo\":" + String(bloccoCicloRapidoUscite ? "true" : "false") + ",";
  j += "\"surriscaldamento\":" + String(allarmeSurriscaldamento ? "true" : "false") + ",";
  j += "\"sogliaSurriscaldamento\":" + String(sogliaSurriscaldamentoC, 1) + ",";
  j += "\"emergManuale\":" + String(gestioneEmergenzaManuale ? "true" : "false") + ",";
  j += "\"emergStop\":" + String(emergenzaStopAttivo ? "true" : "false") + ",";
  j += "\"emergBypass\":" + String(bypassSicurezzaManuale ? "true" : "false") + ",";
  j += "\"notteAuto\":" + String(sospensioneNotteAttiva ? "true" : "false") + ",";
  j += "\"notteAttiva\":" + String(notteAttivaOra ? "true" : "false") + ",";
  j += "\"notteInizio\":" + String(oraInizioNotte) + ",\"notteFine\":" + String(oraFineNotte) + ",";
  j += "\"temp\":" + String(ultimaTemp, 1) + ",\"hum\":" + String(ultimaHum, 0) + ",\"soil\":" + String(ultimoSoilPct) + ",";
  j += "\"soilAuto\":" + String(irrigazioneSoilAuto ? "true" : "false") + ",\"soilTarget\":" + String(sogliaSoilTargetPct, 0) + ",";
  j += "\"soilPausaOre\":" + String(pausaSoilOre, 1) + ",\"soilInPausa\":" + String(inPausaSoilDopoTarget ? "true" : "false") + ",";
  j += "\"soilPausaResiduaSec\":" + String(getPausaSoilResiduaSec()) + ",";
  j += "\"soilIntervalloMin\":" + String(intervalloLetturaSoilMin, 1) + ",\"soilDurataMin\":" + String(durataPompaSoilMin, 1) + ",";
  j += "\"soilInIrrigazione\":" + String(inIrrigazioneSoilAttiva ? "true" : "false") + ",";
  j += "\"soilPompaResiduaSec\":" + String(getPompaSoilResiduaSec()) + ",";
  j += "\"soilCheckResiduaSec\":" + String(getCheckSoilResiduaSec()) + ",";
  j += "\"sogliaTemp\":" + String(sogliaTempVentolaC, 1) + ",\"sogliaHum\":" + String(sogliaHumVentolaPct, 0) + ",";
  j += "\"acqua\":" + String(livelloAcquaCm, 1) + ",\"acqua2\":" + String(livelloAcqua2Cm, 1) + ",";
  j += "\"c1Alt\":" + String(altezzaCisternaCm, 1) + ",\"c1Min\":" + String(sogliaMinimaCm, 1) + ",";
  j += "\"c1Alta\":" + String(sogliaAltaCm, 1) + ",\"c1Max\":" + String(sogliaMassimaC1Cm, 1) + ",";
  j += "\"c2Alt\":" + String(altezzaCisterna2Cm, 1) + ",\"c2Min\":" + String(sogliaMinimaC2Cm, 1) + ",";
  j += "\"c2Avvio\":" + String(sogliaAvvioC2Cm, 1) + ",\"c2Max\":" + String(sogliaMassimaC2Cm, 1) + ",";
  j += "\"allarmeAcqua\":" + String(allarmeAcqua ? "true" : "false") + ",\"allarmeAcqua2\":" + String(allarmeAcqua2 ? "true" : "false") + ",";
  j += "\"allarmeMaxC1\":" + String(allarmeMaxC1 ? "true" : "false") + ",\"allarmeMaxC2\":" + String(allarmeMaxC2 ? "true" : "false") + ",";
  j += "\"pompa\":" + String(statoPompa ? "true" : "false") + ",\"pompa2\":" + String(statoPompa2 ? "true" : "false") + ",";
  j += "\"travaso\":" + String(statoPompaTravaso ? "true" : "false") + ",\"autoTravaso\":" + String(travasoAutomatico ? "true" : "false") + ",";
  j += "\"luce\":" + String(statoLuce ? "true" : "false") + ",\"ventola\":" + String(statoVentola ? "true" : "false") + ",";
  j += "\"umidita34\":" + String(ultimoUmidita34Pct) + ",";
  j += "\"p2DurataMin\":" + String(durataPompa2Min, 1) + ",";
  j += "\"p2PausaMin\":" + String(pausaPompa2Min, 1) + ",";
  j += "\"p2AutoAttiva\":" + String(pompa2AutoAttiva ? "true" : "false") + ",";
  j += "\"p2InPausa\":" + String(inPausaPompa2 ? "true" : "false") + ",";
  j += "\"p2ResiduaSec\":" + String(getPompa2ResiduaSec()) + ",";


  j += "\"sensoriExtra\":[";
  bool first = true;
  for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
    if (!sensoriExtra[i].attivo) continue;
    if (!first) j += ",";
    String v = leggiValoreSensoreExtraFormattato(sensoriExtra[i]);
    j += "{\"idx\":" + String(i) + ",\"nome\":\"" + esc(sensoriExtra[i].nome) + "\",\"pin\":" + String(sensoriExtra[i].pin) +
         ",\"tipo\":\"" + esc(sensoriExtra[i].tipo) + "\",\"minRaw\":" + String(sensoriExtra[i].minRaw) +
         ",\"maxRaw\":" + String(sensoriExtra[i].maxRaw) + ",\"guasto\":" + String(sensoriExtra[i].guastoLettura ? "true" : "false") +
         ",\"valore\":\"" + esc(v.c_str()) + "\"}";
    first = false;
  }
  j += "],\"bottoniExtra\":[";
  first = true;
  for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
    if (!bottoniExtra[i].attivo) continue;
    if (!first) j += ",";
    j += "{\"idx\":" + String(i) + ",\"nome\":\"" + esc(bottoniExtra[i].nome) + "\",\"pin\":" + String(bottoniExtra[i].pin) +
         ",\"guasto\":" + String(bottoniExtra[i].guastoPin ? "true" : "false") + ",\"stato\":" + String(bottoniExtra[i].stato ? "true" : "false") + "}";
    first = false;
  }
  return j + "]}";
}

void sendJson() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", creaJsonStato());
}

void handleWifiCfg() {
  if (server.hasArg("ssid")) {
    String s = server.arg("ssid"); s.trim();
    String p = server.hasArg("pass") ? server.arg("pass") : "";
    if (!s.isEmpty()) { salvaWifiNvs(s, p); riconnessioneWifiRichiesta = true; }
  }
  sendJson();
}

void handleCisterneCfg() {
  bool aggiornato = false;
  if (server.hasArg("reset") && server.arg("reset") == "1") {
    altezzaCisternaCm = DEFAULT_C1_ALT; sogliaMinimaCm = DEFAULT_C1_MIN; sogliaAltaCm = DEFAULT_C1_ALTA; sogliaMassimaC1Cm = DEFAULT_C1_MAX;
    altezzaCisterna2Cm = DEFAULT_C2_ALT; sogliaMinimaC2Cm = DEFAULT_C2_MIN; sogliaAvvioC2Cm = DEFAULT_C2_AVVIO; sogliaMassimaC2Cm = DEFAULT_C2_MAX;
    aggiornato = true;
  } else {
    float c1Alt = server.hasArg("c1Alt") ? server.arg("c1Alt").toFloat() : altezzaCisternaCm;
    float c1Min = server.hasArg("c1Min") ? server.arg("c1Min").toFloat() : sogliaMinimaCm;
    float c1Alta = server.hasArg("c1Alta") ? server.arg("c1Alta").toFloat() : sogliaAltaCm;
    float c1Max = server.hasArg("c1Max") ? server.arg("c1Max").toFloat() : sogliaMassimaC1Cm;
    float c2Alt = server.hasArg("c2Alt") ? server.arg("c2Alt").toFloat() : altezzaCisterna2Cm;
    float c2Min = server.hasArg("c2Min") ? server.arg("c2Min").toFloat() : sogliaMinimaC2Cm;
    float c2Avvio = server.hasArg("c2Avvio") ? server.arg("c2Avvio").toFloat() : sogliaAvvioC2Cm;
    float c2Max = server.hasArg("c2Max") ? server.arg("c2Max").toFloat() : sogliaMassimaC2Cm;

    bool c1Valida = (c1Alt >= 5.0f && c1Alt <= 400.0f && c1Min >= 0.0f && c1Min < c1Alt && c1Alta > c1Min && c1Alta <= c1Alt && c1Max > c1Min && c1Max <= c1Alt);
    bool c2Valida = (c2Alt >= 5.0f && c2Alt <= 400.0f && c2Min >= 0.0f && c2Min < c2Alt && c2Avvio > c2Min && c2Avvio <= c2Alt && c2Max > c2Min && c2Max <= c2Alt);

    if (c1Valida && c2Valida) {
      altezzaCisternaCm = c1Alt; sogliaMinimaCm = c1Min; sogliaAltaCm = c1Alta; sogliaMassimaC1Cm = c1Max;
      altezzaCisterna2Cm = c2Alt; sogliaMinimaC2Cm = c2Min; sogliaAvvioC2Cm = c2Avvio; sogliaMassimaC2Cm = c2Max;
      aggiornato = true;
    }
  }
  if (aggiornato) { salvaConfigNvs(); aggiornaLivelloAcqua(); }
  sendJson();
}

void applicaEmergCmd(const String &emergCmd) {
  if (emergCmd == "stop") {
    emergenzaStopAttivo = !emergenzaStopAttivo;
    if (emergenzaStopAttivo) spegniUscitePerEmergenza(false);
  } else if (emergCmd == "batteria") {
    impostaLineaBatteria(!batteriaAusiliariaOn);
    salvaConfigNvs();
  } else if (emergCmd == "auto-batteria") {
    autoBatteriaSuGuasto = !autoBatteriaSuGuasto;
    salvaConfigNvs();
  } else if (emergCmd == "bypass") {
    gestioneEmergenzaManuale = true;
    bypassSicurezzaManuale = !bypassSicurezzaManuale;
    salvaConfigNvs();
  } else if (emergCmd == "ventilazione-emergenza") {
    gestioneEmergenzaManuale = true;
    if (!emergenzaStopAttivo && !cutoffBatteriaAttivo) {
      bool nextV = !statoVentola;
      ventolaSpentaManualmente = !nextV;
      impostaReleUscita(PIN_VENTOLA, statoVentola, nextV);
    }
  } else if (emergCmd == "forza-travaso" && !emergenzaStopAttivo && !cutoffBatteriaAttivo) {
    gestioneEmergenzaManuale = true;
    impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, !statoPompaTravaso);
  } else if (emergCmd == "svuota-c1" && !emergenzaStopAttivo && !cutoffBatteriaAttivo) {
    gestioneEmergenzaManuale = true;
    impostaReleUscita(PIN_POMPA2, statoPompa2, !statoPompa2);
  } else if (emergCmd == "reset-guasti") {
    resetTuttiGuasti();
  }
}

void handleEmergCfg() {
  bool salva = false;
  if (server.hasArg("mode") && server.arg("mode") == "toggle") {
    gestioneEmergenzaManuale = !gestioneEmergenzaManuale;
    if (!gestioneEmergenzaManuale) bypassSicurezzaManuale = false;
    salva = true;
  }
  if (server.hasArg("maxTemp")) {
    float mt = server.arg("maxTemp").toFloat();
    if (mt >= 25.0f && mt <= 75.0f) { sogliaSurriscaldamentoC = mt; salva = true; }
  }
  if (server.hasArg("cutoffV")) {
    float cv = server.arg("cutoffV").toFloat();
    if (cv >= 2.50f && cv <= 4.50f) { tensioneCutoffBatteriaV = cv; salva = true; }
  }
  if (server.hasArg("cmd")) {
    String cmd = server.arg("cmd");
    applicaEmergCmd(cmd);
    if (cmd == "batteria" || cmd == "auto-batteria" || cmd == "bypass") salva = true;
  }
  if (salva) salvaConfigNvs();
  aggiornaStatoNotte();
  sendJson();
}

void handleNotteCfg() {
  if (server.hasArg("reset") && server.arg("reset") == "1") {
    sospensioneNotteAttiva = false; oraInizioNotte = 22; oraFineNotte = 6; notteAttivaOra = carichiSpentiPerNotte = false;
  } else {
    if (server.hasArg("toggle") && server.arg("toggle") == "1") sospensioneNotteAttiva = !sospensioneNotteAttiva;
    if (server.hasArg("inizio")) { int h = server.arg("inizio").toInt(); if (h >= 0 && h <= 23) oraInizioNotte = h; }
    if (server.hasArg("fine"))   { int h = server.arg("fine").toInt();   if (h >= 0 && h <= 23) oraFineNotte = h; }
  }
  salvaConfigNvs();
  aggiornaStatoNotte();
  sendJson();
}

void handleSoilCfg() {
  if (server.hasArg("toggle") && server.arg("toggle") == "1") {
    irrigazioneSoilAuto = !irrigazioneSoilAuto;
    if (!irrigazioneSoilAuto) {
      inPausaSoilDopoTarget = inAttesaRiletturaPostPompa = false;
      if (pompaAutoTerrenoAttiva || inIrrigazioneSoilAttiva) fermaPompa1();
    } else {
      primaLetturaSoilFatta = false;
    }
  }
  if (server.hasArg("intervalloMin")) {
    float im = server.arg("intervalloMin").toFloat();
    if (im >= 1.0f && im <= 1440.0f) { intervalloLetturaSoilMin = im; primaLetturaSoilFatta = false; }
  }
  if (server.hasArg("durataMin")) {
    float dm = server.arg("durataMin").toFloat();
    if (dm >= 0.5f && dm <= 120.0f) durataPompaSoilMin = dm;
  }
  if (server.hasArg("target")) {
    float t = server.arg("target").toFloat();
    if (t >= 5.0f && t <= 100.0f) { sogliaSoilTargetPct = t; inPausaSoilDopoTarget = false; }
  }
  if (server.hasArg("pausa")) {
    float p = server.arg("pausa").toFloat();
    if (p >= 0.5f && p <= 72.0f) { pausaSoilOre = p; inPausaSoilDopoTarget = false; }
  }
  salvaConfigNvs();
  if (server.hasArg("leggiOra") && server.arg("leggiOra") == "1") {
    aggiornaUmiditaTerreno();
    ultimoControlloSoilMs = millis();
    primaLetturaSoilFatta = true;
  } else {
    gestisciIrrigazioneTerreno();
  }
  sendJson();
}
void handlePompa2Cfg() {
  if (server.hasArg("durataMin")) {
    float dm = server.arg("durataMin").toFloat();
    if (dm >= 0.1f && dm <= 120.0f) durataPompa2Min = dm;
  }
  if (server.hasArg("pausaMin")) {
    float pm = server.arg("pausaMin").toFloat();
    if (pm >= 0.5f && pm <= 1440.0f) pausaPompa2Min = pm;
  }
  salvaConfigNvs();
  sendJson();
}

void handleSoglie() {
  if (server.hasArg("temp")) { float t = server.arg("temp").toFloat(); if (t >= 5 && t <= 60) sogliaTempVentolaC = t; }
  if (server.hasArg("hum"))  { float h = server.arg("hum").toFloat();  if (h >= 10 && h <= 100) sogliaHumVentolaPct = h; }
  salvaConfigNvs();
  ventolaSpentaManualmente = false;
  aggiornaClimaEVentola();
  sendJson();
}

void handleAddSns() {
  if (server.hasArg("nome") && server.hasArg("pin")) {
    String nome = server.arg("nome"); nome.trim();
    int pin = server.arg("pin").toInt();
    String tipo = server.hasArg("tipo") ? server.arg("tipo") : "pct";
    if (tipo != "pct" && tipo != "raw" && tipo != "dig") tipo = "pct";
    if (!nome.isEmpty() && pin >= 0 && pin <= 39) {
      for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
        if (!sensoriExtra[i].attivo) {
          sensoriExtra[i].attivo = true;
          nome.substring(0, 31).toCharArray(sensoriExtra[i].nome, 32);
          sensoriExtra[i].pin = pin;
          tipo.substring(0, 7).toCharArray(sensoriExtra[i].tipo, 8);
          sensoriExtra[i].minRaw = server.hasArg("min") ? constrain(server.arg("min").toInt(), 0, 4095) : 0;
          sensoriExtra[i].maxRaw = server.hasArg("max") ? constrain(server.arg("max").toInt(), 0, 4095) : 4095;
          sensoriExtra[i].ultimoPct = 0;
          sensoriExtra[i].guastoLettura = false;
          configuraPinSensoreExtra(pin, sensoriExtra[i].tipo);
          salvaSensoriNvs();
          break;
        }
      }
    }
  }
  sendJson();
}

void handleEditSns() {
  int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
  if (idx >= 0 && idx < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo) {
    if (server.hasArg("nome")) { String n = server.arg("nome"); n.trim(); if (!n.isEmpty()) n.substring(0, 31).toCharArray(sensoriExtra[idx].nome, 32); }
    if (server.hasArg("pin"))  { int p = server.arg("pin").toInt(); if (p >= 0 && p <= 39) sensoriExtra[idx].pin = p; }
    if (server.hasArg("tipo")) { String t = server.arg("tipo"); if (t == "pct" || t == "raw" || t == "dig") t.substring(0, 7).toCharArray(sensoriExtra[idx].tipo, 8); }
    if (server.hasArg("min"))  sensoriExtra[idx].minRaw = constrain(server.arg("min").toInt(), 0, 4095);
    if (server.hasArg("max"))  sensoriExtra[idx].maxRaw = constrain(server.arg("max").toInt(), 0, 4095);
    configuraPinSensoreExtra(sensoriExtra[idx].pin, sensoriExtra[idx].tipo);
    salvaSensoriNvs();
  }
  sendJson();
}

void handleMoveSns() {
  if (!server.hasArg("idx") || !server.hasArg("dir")) { sendJson(); return; }
  int idx = server.arg("idx").toInt(), dir = server.arg("dir").toInt(), tgt = idx + (dir < 0 ? -1 : 1);
  if (idx >= 0 && idx < MAX_SENSORI_EXTRA && tgt >= 0 && tgt < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo && sensoriExtra[tgt].attivo) {
    SensoreExtra tmp = sensoriExtra[idx]; sensoriExtra[idx] = sensoriExtra[tgt]; sensoriExtra[tgt] = tmp;
    salvaSensoriNvs();
  }
  sendJson();
}

void handleDelSns() {
  int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
  if (idx >= 0 && idx < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo) {
    sensoriExtra[idx].attivo = false;
    compattaArray(sensoriExtra, MAX_SENSORI_EXTRA);
    salvaSensoriNvs();
  }
  sendJson();
}

void handleAddBtn() {
  if (server.hasArg("nome") && server.hasArg("pin")) {
    String nome = server.arg("nome"); nome.trim();
    int pin = server.arg("pin").toInt();
    if (!nome.isEmpty() && isPinUscitaValido(pin)) {
      for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
        if (!bottoniExtra[i].attivo) {
          bottoniExtra[i].attivo = true;
          nome.substring(0, 31).toCharArray(bottoniExtra[i].nome, 32);
          bottoniExtra[i].pin = pin;
          bottoniExtra[i].stato = bottoniExtra[i].guastoPin = false;
          pinMode(pin, OUTPUT); digitalWrite(pin, HIGH);
          salvaBottoniNvs();
          break;
        }
      }
    }
  }
  sendJson();
}

void handleEditBtn() {
  int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
  if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo) {
    if (isPinUscitaValido(bottoniExtra[idx].pin)) digitalWrite(bottoniExtra[idx].pin, HIGH);
    if (server.hasArg("nome")) { String n = server.arg("nome"); n.trim(); if (!n.isEmpty()) n.substring(0, 31).toCharArray(bottoniExtra[idx].nome, 32); }
    if (server.hasArg("pin"))  { int p = server.arg("pin").toInt(); if (isPinUscitaValido(p)) bottoniExtra[idx].pin = p; }
    bottoniExtra[idx].stato = false;
    if (isPinUscitaValido(bottoniExtra[idx].pin)) { pinMode(bottoniExtra[idx].pin, OUTPUT); digitalWrite(bottoniExtra[idx].pin, HIGH); }
    salvaBottoniNvs();
  }
  sendJson();
}

void handleMoveBtn() {
  if (!server.hasArg("idx") || !server.hasArg("dir")) { sendJson(); return; }
  int idx = server.arg("idx").toInt(), dir = server.arg("dir").toInt(), tgt = idx + (dir < 0 ? -1 : 1);
  if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && tgt >= 0 && tgt < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo && bottoniExtra[tgt].attivo) {
    BottoneExtra tmp = bottoniExtra[idx]; bottoniExtra[idx] = bottoniExtra[tgt]; bottoniExtra[tgt] = tmp;
    salvaBottoniNvs();
  }
  sendJson();
}

void handleDelBtn() {
  int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
  if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo) {
    if (isPinUscitaValido(bottoniExtra[idx].pin)) digitalWrite(bottoniExtra[idx].pin, HIGH);
    bottoniExtra[idx].attivo = false;
    compattaArray(bottoniExtra, MAX_BOTTONI_EXTRA);
    salvaBottoniNvs();
  }
  sendJson();
}

void handleToggleExtra() {
  int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
  if (!emergenzaStopAttivo && !cutoffBatteriaAttivo && idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo && !bottoniExtra[idx].guastoPin) {
    if (!(bloccoCicloRapidoUscite && !bypassSicurezzaManuale)) {
      impostaReleUscita(bottoniExtra[idx].pin, bottoniExtra[idx].stato, !bottoniExtra[idx].stato);
    }
  }
  sendJson();
}

void applicaToggleDispositivo(const String &dev) {
  if (emergenzaStopAttivo || cutoffBatteriaAttivo) { spegniUscitePerEmergenza(false); return; }
  bool bypass = bypassSicurezzaManuale;
  if (dev == "autotravaso") {
    travasoAutomatico = !travasoAutomatico;
    if (!travasoAutomatico && statoPompaTravaso) impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, false);
    return;
  }
  if (bloccoCicloRapidoUscite && !bypass && dev != "ventola") return;

  if (dev == "pompa") {
    if (!statoPompa) {
      if ((!allarmeMaxC2 && !allarmeAcqua) || bypass) { pompaSpentaManualmente = false; impostaReleUscita(PIN_POMPA, statoPompa, true); }
    } else {
      fermaPompa1();
      if (livelloAcquaCm >= sogliaAltaCm) pompaSpentaManualmente = true;
    }
  } else if (dev == "pompa2") {
    impostaReleUscita(PIN_POMPA2, statoPompa2, (!allarmeAcqua || bypass) ? !statoPompa2 : false);
  } else if (dev == "travaso") {
    impostaReleUscita(PIN_POMPA_TRAVASO, statoPompaTravaso, (!allarmeAcqua2 || bypass) ? !statoPompaTravaso : false);
  } else if (dev == "luce") {
    if (!allarmeSurriscaldamento || bypass) impostaReleUscita(PIN_LUCE, statoLuce, !statoLuce);
  } else if (dev == "ventola") {
    bool n = !statoVentola;
    impostaReleUscita(PIN_VENTOLA, statoVentola, n);
    ventolaSpentaManualmente = !n;
    if (!n) ventolaAutoAttiva = false;
  }
}

void handleToggle() {
  if (server.hasArg("dev")) applicaToggleDispositivo(server.arg("dev"));
  sendJson();
}

bool assicuraTokenFirebase() {
  unsigned long ora = millis();
  if (!firebaseIdToken.isEmpty() && ((ora - ultimoFirebaseTokenMs) < FIREBASE_TOKEN_MS)) return true;

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = "https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=" + String(SECRET_FIREBASE_API_KEY);
  if (!http.begin(client, url)) return false;

  http.addHeader("Content-Type", "application/json");
  JsonDocument reqDoc;
  reqDoc["email"] = SECRET_FIREBASE_EMAIL;
  reqDoc["password"] = SECRET_FIREBASE_PASS;
  reqDoc["returnSecureToken"] = true;
  String payload;
  serializeJson(reqDoc, payload);

  int code = http.POST(payload);
  if (code == 200) {
    JsonDocument resDoc;
    if (!deserializeJson(resDoc, http.getString()) && resDoc["idToken"].is<const char*>()) {
      firebaseIdToken = String(resDoc["idToken"].as<const char*>());
      ultimoFirebaseTokenMs = ora;
      http.end();
      return true;
    }
  }
  http.end();
  return false;
}

void applicaComandoRemotoEsteso(JsonObjectConst cmdObj) {
  if (!cmdObj["action"].is<const char*>()) return;
  String action = String(cmdObj["action"].as<const char*>());
  if (action.isEmpty()) return;

  if (action == "set-wifi") {
    String s = cmdObj["ssid"].is<const char*>() ? String(cmdObj["ssid"].as<const char*>()) : "";
    s.trim();
    String p = cmdObj["pass"].is<const char*>() ? String(cmdObj["pass"].as<const char*>()) : "";
    if (!s.isEmpty()) { salvaWifiNvs(s, p); riconnessioneWifiRichiesta = true; }
  } else if (action == "set-clima") {
    if (cmdObj["sogliaTemp"].is<float>() || cmdObj["sogliaTemp"].is<int>()) {
      float t = cmdObj["sogliaTemp"].as<float>();
      if (t >= 5.0f && t <= 60.0f) sogliaTempVentolaC = t;
    }
    if (cmdObj["sogliaHum"].is<float>() || cmdObj["sogliaHum"].is<int>()) {
      float h = cmdObj["sogliaHum"].as<float>();
      if (h >= 10.0f && h <= 100.0f) sogliaHumVentolaPct = h;
    }
    salvaConfigNvs(); ventolaSpentaManualmente = false; aggiornaClimaEVentola();
  } else if (action == "set-soil") {
    if (cmdObj["soilAuto"].is<bool>()) irrigazioneSoilAuto = cmdObj["soilAuto"].as<bool>();
    if (cmdObj["soilIntervalloMin"].is<float>() || cmdObj["soilIntervalloMin"].is<int>()) {
      float im = cmdObj["soilIntervalloMin"].as<float>();
      if (im >= 1.0f && im <= 1440.0f) { intervalloLetturaSoilMin = im; primaLetturaSoilFatta = false; }
    }
    if (cmdObj["soilDurataMin"].is<float>() || cmdObj["soilDurataMin"].is<int>()) {
      float dm = cmdObj["soilDurataMin"].as<float>();
      if (dm >= 0.5f && dm <= 120.0f) durataPompaSoilMin = dm;
    }
    if (cmdObj["soilTarget"].is<float>() || cmdObj["soilTarget"].is<int>()) {
      float tg = cmdObj["soilTarget"].as<float>();
      if (tg >= 5.0f && tg <= 100.0f) { sogliaSoilTargetPct = tg; inPausaSoilDopoTarget = false; }
    }
    if (cmdObj["soilPausaOre"].is<float>() || cmdObj["soilPausaOre"].is<int>()) {
      float ps = cmdObj["soilPausaOre"].as<float>();
      if (ps >= 0.5f && ps <= 72.0f) { pausaSoilOre = ps; inPausaSoilDopoTarget = false; }
    }
    if (!irrigazioneSoilAuto) {
      inPausaSoilDopoTarget = inAttesaRiletturaPostPompa = false;
      if (pompaAutoTerrenoAttiva || inIrrigazioneSoilAttiva) fermaPompa1();
    }
    salvaConfigNvs(); gestisciIrrigazioneTerreno();
  }else if (action == "set-pompa2") {
    if (cmdObj["p2DurataMin"].is<float>() || cmdObj["p2DurataMin"].is<int>()) {
      float dm = cmdObj["p2DurataMin"].as<float>();
      if (dm >= 0.1f && dm <= 120.0f) durataPompa2Min = dm;
    }
    if (cmdObj["p2PausaMin"].is<float>() || cmdObj["p2PausaMin"].is<int>()) {
      float pm = cmdObj["p2PausaMin"].as<float>();
      if (pm >= 0.5f && pm <= 1440.0f) pausaPompa2Min = pm;
    }
    salvaConfigNvs();
  }

   else if (action == "set-notte") {
    if (cmdObj["notteAuto"].is<bool>()) sospensioneNotteAttiva = cmdObj["notteAuto"].as<bool>();
    if (cmdObj["notteInizio"].is<int>()) oraInizioNotte = constrain(cmdObj["notteInizio"].as<int>(), 0, 23);
    if (cmdObj["notteFine"].is<int>())   oraFineNotte   = constrain(cmdObj["notteFine"].as<int>(),   0, 23);
    salvaConfigNvs(); aggiornaStatoNotte();
  } else if (action == "set-cisterne") {
    float c1Alt = cmdObj["c1Alt"] | altezzaCisternaCm, c1Min = cmdObj["c1Min"] | sogliaMinimaCm, c1Alta = cmdObj["c1Alta"] | sogliaAltaCm, c1Max = cmdObj["c1Max"] | sogliaMassimaC1Cm;
    float c2Alt = cmdObj["c2Alt"] | altezzaCisterna2Cm, c2Min = cmdObj["c2Min"] | sogliaMinimaC2Cm, c2Avvio = cmdObj["c2Avvio"] | sogliaAvvioC2Cm, c2Max = cmdObj["c2Max"] | sogliaMassimaC2Cm;
    bool c1Ok = (c1Alt >= 5.0f && c1Alt <= 400.0f && c1Min >= 0.0f && c1Min < c1Alt && c1Alta > c1Min && c1Alta <= c1Alt && c1Max > c1Min && c1Max <= c1Alt);
    bool c2Ok = (c2Alt >= 5.0f && c2Alt <= 400.0f && c2Min >= 0.0f && c2Min < c2Alt && c2Avvio > c2Min && c2Avvio <= c2Alt && c2Max > c2Min && c2Max <= c2Alt);
    if (c1Ok && c2Ok) {
      altezzaCisternaCm = c1Alt; sogliaMinimaCm = c1Min; sogliaAltaCm = c1Alta; sogliaMassimaC1Cm = c1Max;
      altezzaCisterna2Cm = c2Alt; sogliaMinimaC2Cm = c2Min; sogliaAvvioC2Cm = c2Avvio; sogliaMassimaC2Cm = c2Max;
      salvaConfigNvs(); aggiornaLivelloAcqua();
    }
  } else if (action == "set-sicurezza") {
    if (cmdObj["sogliaSurriscaldamento"].is<float>() || cmdObj["sogliaSurriscaldamento"].is<int>()) {
      float mt = cmdObj["sogliaSurriscaldamento"].as<float>();
      if (mt >= 25.0f && mt <= 75.0f) sogliaSurriscaldamentoC = mt;
    }
    if (cmdObj["tensioneCutoff"].is<float>() || cmdObj["tensioneCutoff"].is<int>()) {
      float cv = cmdObj["tensioneCutoff"].as<float>();
      if (cv >= 2.50f && cv <= 4.50f) tensioneCutoffBatteriaV = cv;
    }
    if (cmdObj["autoBatGuasto"].is<bool>()) autoBatteriaSuGuasto = cmdObj["autoBatGuasto"].as<bool>();
    if (cmdObj["emergBypass"].is<bool>())   bypassSicurezzaManuale = cmdObj["emergBypass"].as<bool>();
    if (cmdObj["emergManuale"].is<bool>())  gestioneEmergenzaManuale = cmdObj["emergManuale"].as<bool>();
    salvaConfigNvs(); aggiornaBatteriaAusiliaria(); aggiornaClimaEVentola();
  } else if (action == "toggle-extra") {
    int idx = cmdObj["idx"] | -1;
    if (!emergenzaStopAttivo && !cutoffBatteriaAttivo && idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo && !bottoniExtra[idx].guastoPin) {
      if (!(bloccoCicloRapidoUscite && !bypassSicurezzaManuale)) impostaReleUscita(bottoniExtra[idx].pin, bottoniExtra[idx].stato, !bottoniExtra[idx].stato);
    }
  } else if (action == "add-btn") {
    String nome = cmdObj["nome"].is<const char*>() ? String(cmdObj["nome"].as<const char*>()) : ""; nome.trim();
    int pin = cmdObj["pin"] | -1;
    if (!nome.isEmpty() && isPinUscitaValido(pin)) {
      for (int i = 0; i < MAX_BOTTONI_EXTRA; i++) {
        if (!bottoniExtra[i].attivo) {
          bottoniExtra[i].attivo = true; nome.substring(0, 31).toCharArray(bottoniExtra[i].nome, 32);
          bottoniExtra[i].pin = pin; bottoniExtra[i].stato = bottoniExtra[i].guastoPin = false;
          pinMode(pin, OUTPUT); digitalWrite(pin, HIGH); salvaBottoniNvs(); break;
        }
      }
    }
  } else if (action == "edit-btn") {
    int idx = cmdObj["idx"] | -1;
    if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo) {
      if (isPinUscitaValido(bottoniExtra[idx].pin)) digitalWrite(bottoniExtra[idx].pin, HIGH);
      if (cmdObj["nome"].is<const char*>()) { String n = String(cmdObj["nome"].as<const char*>()); n.trim(); if (!n.isEmpty()) n.substring(0, 31).toCharArray(bottoniExtra[idx].nome, 32); }
      if (cmdObj["pin"].is<int>()) { int p = cmdObj["pin"].as<int>(); if (isPinUscitaValido(p)) bottoniExtra[idx].pin = p; }
      bottoniExtra[idx].stato = false;
      if (isPinUscitaValido(bottoniExtra[idx].pin)) { pinMode(bottoniExtra[idx].pin, OUTPUT); digitalWrite(bottoniExtra[idx].pin, HIGH); }
      salvaBottoniNvs();
    }
  } else if (action == "move-btn") {
    int idx = cmdObj["idx"] | -1, dir = cmdObj["dir"] | 0, tgt = idx + (dir < 0 ? -1 : 1);
    if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && tgt >= 0 && tgt < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo && bottoniExtra[tgt].attivo) {
      BottoneExtra tmp = bottoniExtra[idx]; bottoniExtra[idx] = bottoniExtra[tgt]; bottoniExtra[tgt] = tmp;
      salvaBottoniNvs();
    }
  } else if (action == "del-btn") {
    int idx = cmdObj["idx"] | -1;
    if (idx >= 0 && idx < MAX_BOTTONI_EXTRA && bottoniExtra[idx].attivo) {
      if (isPinUscitaValido(bottoniExtra[idx].pin)) digitalWrite(bottoniExtra[idx].pin, HIGH);
      bottoniExtra[idx].attivo = false; compattaArray(bottoniExtra, MAX_BOTTONI_EXTRA); salvaBottoniNvs();
    }
  } else if (action == "add-sns") {
    String nome = cmdObj["nome"].is<const char*>() ? String(cmdObj["nome"].as<const char*>()) : ""; nome.trim();
    int pin = cmdObj["pin"] | -1;
    String tipo = cmdObj["tipo"].is<const char*>() ? String(cmdObj["tipo"].as<const char*>()) : "pct";
    if (tipo != "pct" && tipo != "raw" && tipo != "dig") tipo = "pct";
    if (!nome.isEmpty() && pin >= 0 && pin <= 39) {
      for (int i = 0; i < MAX_SENSORI_EXTRA; i++) {
        if (!sensoriExtra[i].attivo) {
          sensoriExtra[i].attivo = true; nome.substring(0, 31).toCharArray(sensoriExtra[i].nome, 32);
          sensoriExtra[i].pin = pin; tipo.substring(0, 7).toCharArray(sensoriExtra[i].tipo, 8);
          sensoriExtra[i].minRaw = constrain(cmdObj["minRaw"] | 0, 0, 4095);
          sensoriExtra[i].maxRaw = constrain(cmdObj["maxRaw"] | 4095, 0, 4095);
          sensoriExtra[i].ultimoPct = 0; sensoriExtra[i].guastoLettura = false;
          configuraPinSensoreExtra(pin, sensoriExtra[i].tipo); salvaSensoriNvs(); break;
        }
      }
    }
  } else if (action == "edit-sns") {
    int idx = cmdObj["idx"] | -1;
    if (idx >= 0 && idx < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo) {
      if (cmdObj["nome"].is<const char*>()) { String n = String(cmdObj["nome"].as<const char*>()); n.trim(); if (!n.isEmpty()) n.substring(0, 31).toCharArray(sensoriExtra[idx].nome, 32); }
      if (cmdObj["pin"].is<int>()) { int p = server.hasArg("pin") ? server.arg("pin").toInt() : cmdObj["pin"].as<int>(); if (p >= 0 && p <= 39) sensoriExtra[idx].pin = p; }
      if (cmdObj["tipo"].is<const char*>()) { String t = String(cmdObj["tipo"].as<const char*>()); if (t == "pct" || t == "raw" || t == "dig") t.substring(0, 7).toCharArray(sensoriExtra[idx].tipo, 8); }
      if (cmdObj["minRaw"].is<int>()) sensoriExtra[idx].minRaw = constrain(cmdObj["minRaw"].as<int>(), 0, 4095);
      if (cmdObj["maxRaw"].is<int>()) sensoriExtra[idx].maxRaw = constrain(cmdObj["maxRaw"].as<int>(), 0, 4095);
      configuraPinSensoreExtra(sensoriExtra[idx].pin, sensoriExtra[idx].tipo);
      salvaSensoriNvs();
    }
  } else if (action == "move-sns") {
    int idx = cmdObj["idx"] | -1, dir = cmdObj["dir"] | 0, tgt = idx + (dir < 0 ? -1 : 1);
    if (idx >= 0 && idx < MAX_SENSORI_EXTRA && tgt >= 0 && tgt < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo && sensoriExtra[tgt].attivo) {
      SensoreExtra tmp = sensoriExtra[idx]; sensoriExtra[idx] = sensoriExtra[tgt]; sensoriExtra[tgt] = tmp;
      salvaSensoriNvs();
    }
  } else if (action == "del-sns") {
    int idx = cmdObj["idx"] | -1;
    if (idx >= 0 && idx < MAX_SENSORI_EXTRA && sensoriExtra[idx].attivo) {
      sensoriExtra[idx].attivo = false; compattaArray(sensoriExtra, MAX_SENSORI_EXTRA); salvaSensoriNvs();
    }
  }
}

void eseguiComandoRemotoFirebase(const String &rawJson) {
  if (rawJson.isEmpty() || rawJson == "null") return;
  JsonDocument doc;
  if (deserializeJson(doc, rawJson)) return;
  JsonObjectConst obj = doc.as<JsonObjectConst>();
  if (obj.isNull()) return;

  if (obj["dev"].is<const char*>()) {
    String dev = String(obj["dev"].as<const char*>());
    if (!dev.isEmpty()) applicaToggleDispositivo(dev);
  }
  if (obj["emergCmd"].is<const char*>()) {
    String emergCmd = String(obj["emergCmd"].as<const char*>());
    if (!emergCmd.isEmpty()) applicaEmergCmd(emergCmd);
  }
  applicaComandoRemotoEsteso(obj);
}

void gestisciFirebaseSync() {
#if defined(ENABLE_FIREBASE) && ENABLE_FIREBASE
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Firebase skip: WiFi non connesso");
    return;
  }
  unsigned long ora = millis();
  if ((ora - ultimoFirebaseSyncMs) < FIREBASE_SYNC_MS) return;
  ultimoFirebaseSyncMs = ora;
  if (!assicuraTokenFirebase()) {
    Serial.println("Errore token Firebase");
    return;
  }
  Serial.println("Token Firebase OK");

  String baseUrl = String(SECRET_FIREBASE_DB_URL);
  while (baseUrl.endsWith("/")) baseUrl.remove(baseUrl.length() - 1);

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;

  String cmdUrl = baseUrl + "/serra/comandi.json?auth=" + firebaseIdToken;
  if (http.begin(client, cmdUrl)) {
    int code = http.GET();
    Serial.print("GET comandi code: ");
    Serial.println(code);
    if (code == 200) {
      String body = http.getString();
      body.trim();
      Serial.print("Body comandi: ");
      Serial.println(body);
      if (!body.isEmpty() && body != "null") {
        eseguiComandoRemotoFirebase(body);
        http.end();
        HTTPClient delHttp;
        if (delHttp.begin(client, cmdUrl)) {
          int delCode = delHttp.sendRequest("DELETE");
          Serial.print("DELETE comandi code: ");
          Serial.println(delCode);
          delHttp.end();
        }
      } else {
        http.end();
      }
    } else {
      if (code == 401) firebaseIdToken = "";
      http.end();
    }
  }

  String statoUrl = baseUrl + "/serra/stato.json?auth=" + firebaseIdToken;
  if (http.begin(client, statoUrl)) {
    http.addHeader("Content-Type", "application/json");
    int putCode = http.PUT(creaJsonStato());
    Serial.print("PUT stato code: ");
    Serial.println(putCode);
    if (putCode == 401) firebaseIdToken = "";
    http.end();
  }
#endif
}


const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="it" data-theme="dark">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, viewport-fit=cover">
  <meta name="apple-mobile-web-app-capable" content="yes">
  <meta name="theme-color" content="#0b1215">
  <title>Serra Smart OS</title>
  <style>
    :root {
      --bg: #0b1215;
      --bg-accent: radial-gradient(900px 500px at 15% -10%, rgba(16,185,129,.16), transparent 60%),
                   radial-gradient(800px 450px at 90% 0%, rgba(14,165,233,.14), transparent 60%);
      --card: rgba(20, 30, 36, 0.82);
      --card-solid: #152026;
      --card-hover: rgba(28, 42, 50, 0.92);
      --input-bg: rgba(255, 255, 255, 0.06);
      --border: rgba(255, 255, 255, 0.09);
      --border-strong: rgba(255, 255, 255, 0.16);
      --text: #f1f5f9;
      --muted: #94a3b8;
      --subtle: #64748b;
      --emerald: #10b981;
      --emerald-soft: rgba(16, 185, 129, 0.16);
      --cyan: #0ea5e9;
      --cyan-soft: rgba(14, 165, 233, 0.16);
      --amber: #f59e0b;
      --amber-soft: rgba(245, 158, 11, 0.16);
      --red: #ef4444;
      --red-soft: rgba(239, 68, 68, 0.16);
      --shadow: 0 10px 30px -10px rgba(0, 0, 0, 0.5);
      --nav-bg: rgba(15, 23, 28, 0.90);
      --radius-lg: 22px;
      --radius-md: 16px;
      --radius-sm: 12px;
    }

    html[data-theme="light"] {
      --bg: #f1f5f9;
      --bg-accent: radial-gradient(900px 500px at 15% -10%, rgba(16,185,129,.12), transparent 60%),
                   radial-gradient(800px 450px at 90% 0%, rgba(14,165,233,.12), transparent 60%);
      --card: rgba(255, 255, 255, 0.92);
      --card-solid: #ffffff;
      --card-hover: #f8fafc;
      --input-bg: #f1f5f9;
      --border: rgba(15, 23, 42, 0.09);
      --border-strong: rgba(15, 23, 42, 0.16);
      --text: #0f172a;
      --muted: #475569;
      --subtle: #64748b;
      --emerald: #059669;
      --emerald-soft: rgba(5, 150, 105, 0.13);
      --cyan: #0284c7;
      --cyan-soft: rgba(2, 132, 199, 0.13);
      --amber: #d97706;
      --amber-soft: rgba(217, 119, 6, 0.13);
      --red: #dc2626;
      --red-soft: rgba(220, 38, 38, 0.12);
      --shadow: 0 8px 24px -8px rgba(15, 23, 42, 0.10);
      --nav-bg: rgba(255, 255, 255, 0.92);
    }

    * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
    body {
      margin: 0;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      background: var(--bg-accent), var(--bg);
      color: var(--text);
      line-height: 1.4;
      min-height: 100vh;
      padding: max(14px, env(safe-area-inset-top)) 14px calc(92px + env(safe-area-inset-bottom));
      -webkit-font-smoothing: antialiased;
    }
    @media (min-width: 768px) {
      body { padding: 24px 24px 48px; }
    }

    .app { max-width: 1040px; margin: 0 auto; }

    .topbar {
      display: flex; justify-content: space-between; align-items: center;
      gap: 12px; flex-wrap: wrap; margin-bottom: 16px;
    }
    .brand { display: flex; align-items: center; gap: 12px; }
    .brand-logo {
      width: 42px; height: 42px; border-radius: 14px;
      background: linear-gradient(135deg, var(--emerald), var(--cyan));
      display: flex; align-items: center; justify-content: center;
      color: #fff; box-shadow: 0 6px 16px rgba(16, 185, 129, 0.3);
      flex-shrink: 0;
    }
    .brand-title { font-size: 1.35rem; font-weight: 800; letter-spacing: -0.02em; margin: 0; }
    .brand-sub { font-size: 0.78rem; color: var(--muted); display: flex; align-items: center; gap: 6px; margin-top: 2px; }
    .live-dot {
      width: 8px; height: 8px; border-radius: 50%; background: var(--emerald);
      box-shadow: 0 0 0 0 rgba(16, 185, 129, 0.7);
      animation: pulse 2s infinite;
    }
    .live-dot.offline { background: var(--red); animation: none; }
    @keyframes pulse {
      0% { box-shadow: 0 0 0 0 rgba(16, 185, 129, 0.6); }
      70% { box-shadow: 0 0 0 7px rgba(16, 185, 129, 0); }
      100% { box-shadow: 0 0 0 0 rgba(16, 185, 129, 0); }
    }

    .topbar-right { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
    .chip {
      padding: 7px 12px; border-radius: 999px; font-size: 0.78rem; font-weight: 600;
      background: var(--card); border: 1px solid var(--border); color: var(--muted);
      backdrop-filter: blur(16px); display: inline-flex; align-items: center; gap: 6px;
      font-variant-numeric: tabular-nums;
    }
    .chip.ok { background: var(--emerald-soft); color: var(--emerald); border-color: rgba(16,185,129,.3); }
    .chip.warn { background: var(--amber-soft); color: var(--amber); border-color: rgba(245,158,11,.35); }
    .chip.crit { background: var(--red-soft); color: var(--red); border-color: rgba(239,68,68,.4); }
    .icon-btn {
      width: 38px; height: 38px; border-radius: 50%; border: 1px solid var(--border);
      background: var(--card); color: var(--text); cursor: pointer;
      display: inline-flex; align-items: center; justify-content: center;
      transition: transform .15s, background .2s;
    }
    .icon-btn:active { transform: scale(0.92); }

    .desktop-tabs {
      display: none; gap: 6px; padding: 6px; border-radius: 16px;
      background: var(--card); border: 1px solid var(--border);
      margin-bottom: 18px; backdrop-filter: blur(16px);
    }
    @media (min-width: 768px) { .desktop-tabs { display: flex; } }
    .d-tab {
      flex: 1; border: none; background: transparent; color: var(--muted);
      padding: 10px 14px; border-radius: 12px; font-size: 0.88rem; font-weight: 600;
      cursor: pointer; display: flex; align-items: center; justify-content: center; gap: 8px;
      transition: all .2s; font-family: inherit;
    }
    .d-tab:hover { color: var(--text); }
    .d-tab.active { background: var(--emerald-soft); color: var(--emerald); }

    .bottom-nav {
      position: fixed; left: 12px; right: 12px; bottom: max(10px, env(safe-area-inset-bottom));
      background: var(--nav-bg); backdrop-filter: blur(22px); -webkit-backdrop-filter: blur(22px);
      border: 1px solid var(--border-strong); border-radius: 22px;
      display: grid; grid-template-columns: repeat(4, 1fr); padding: 6px;
      box-shadow: 0 12px 32px rgba(0,0,0,0.45); z-index: 90;
    }
    @media (min-width: 768px) { .bottom-nav { display: none; } }
    .m-tab {
      border: none; background: transparent; color: var(--muted);
      padding: 7px 4px; border-radius: 16px; font-size: 0.7rem; font-weight: 600;
      display: flex; flex-direction: column; align-items: center; gap: 3px;
      cursor: pointer; position: relative; font-family: inherit;
    }
    .m-tab.active { color: var(--emerald); background: var(--emerald-soft); }
    .nav-badge {
      display: none; background: var(--red); color: #fff; font-size: 0.65rem; font-weight: 800;
      min-width: 17px; height: 17px; padding: 0 5px; border-radius: 999px;
      align-items: center; justify-content: center;
    }
    .m-tab .nav-badge { position: absolute; top: 3px; right: 18%; }
    .nav-badge.show { display: inline-flex; }

    .alerts-wrap { display: none; flex-direction: column; gap: 8px; margin-bottom: 16px; }
    .alerts-wrap.show { display: flex; }
    .alert-item {
      display: flex; align-items: center; justify-content: space-between; gap: 12px;
      padding: 12px 15px; border-radius: var(--radius-md); font-size: 0.85rem; font-weight: 600;
      border: 1px solid transparent; backdrop-filter: blur(16px);
    }
    .alert-item.ok { background: var(--emerald-soft); border-color: rgba(16,185,129,.35); color: var(--emerald); }
    .alert-item.crit { background: var(--red-soft); border-color: rgba(239,68,68,.4); color: var(--red); }
    .alert-item.warn { background: var(--amber-soft); border-color: rgba(245,158,11,.4); color: var(--amber); }
    .alert-item.info { background: var(--cyan-soft); border-color: rgba(14,165,233,.4); color: var(--cyan); }
    .alert-left { display: flex; align-items: center; gap: 10px; }
    .alert-btn {
      background: rgba(255,255,255,0.14); border: 1px solid currentColor; color: inherit;
      padding: 5px 10px; border-radius: 999px; font-size: 0.74rem; font-weight: 700;
      cursor: pointer; white-space: nowrap; font-family: inherit;
    }

    .tab-pane { display: none; animation: fadeIn .2s ease; }
    .tab-pane.active { display: block; }
    @keyframes fadeIn { from { opacity: 0; transform: translateY(4px); } to { opacity: 1; transform: translateY(0); } }

    .sec-head {
      display: flex; justify-content: space-between; align-items: center;
      margin: 20px 2px 10px; gap: 8px;
    }
    .sec-head:first-child { margin-top: 4px; }
    .sec-title { font-size: 0.82rem; font-weight: 700; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); margin: 0; }
    .sec-link { background: none; border: none; color: var(--cyan); font-size: 0.8rem; font-weight: 600; cursor: pointer; padding: 0; }

    .bento-4 { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; }
    @media (min-width: 820px) { .bento-4 { grid-template-columns: repeat(4, minmax(0, 1fr)); } }

    .b-card {
      background: var(--card); border: 1px solid var(--border); border-radius: var(--radius-lg);
      padding: 16px; box-shadow: var(--shadow); backdrop-filter: blur(18px);
      display: flex; flex-direction: column; justify-content: space-between; position: relative;
      transition: border-color .2s;
    }
    .b-card.danger { border-color: var(--red); background: var(--red-soft); }
    .b-card.warn { border-color: var(--amber); }
    .b-top { display: flex; justify-content: space-between; align-items: center; gap: 8px; margin-bottom: 10px; }
    .b-icon {
      width: 36px; height: 36px; border-radius: 11px; display: flex; align-items: center; justify-content: center;
      flex-shrink: 0;
    }
    .b-icon.temp { background: var(--amber-soft); color: var(--amber); }
    .b-icon.hum  { background: var(--cyan-soft); color: var(--cyan); }
    .b-icon.soil { background: var(--emerald-soft); color: var(--emerald); }
    .b-icon.bat  { background: rgba(139,92,246,.16); color: #a78bfa; }
    .b-label { font-size: 0.8rem; font-weight: 600; color: var(--muted); }
    .b-val { font-size: 1.75rem; font-weight: 800; letter-spacing: -0.03em; font-variant-numeric: tabular-nums; line-height: 1.1; }
    .b-unit { font-size: 0.95rem; font-weight: 600; color: var(--muted); margin-left: 2px; }
    .prog-track { width: 100%; height: 6px; background: var(--input-bg); border-radius: 999px; overflow: hidden; margin: 10px 0 6px; }
    .prog-fill { height: 100%; border-radius: 999px; transition: width .4s ease, background .3s; }
    .b-sub { font-size: 0.74rem; color: var(--muted); font-variant-numeric: tabular-nums; }

    .weather-card {
      background: var(--card); border: 1px solid var(--border); border-radius: var(--radius-lg);
      padding: 16px; box-shadow: var(--shadow); backdrop-filter: blur(18px);
    }
    .weather-top {
      display: flex; justify-content: space-between; align-items: center;
      gap: 12px; flex-wrap: wrap; margin-bottom: 12px;
    }
    .weather-now { display: flex; align-items: center; gap: 12px; }
    .weather-ico-big { font-size: 2rem; line-height: 1; }
    .weather-temp-big { font-size: 1.7rem; font-weight: 800; font-variant-numeric: tabular-nums; line-height: 1.05; }
    .weather-loc { font-size: 0.78rem; color: var(--muted); margin-top: 2px; }
    .weather-days {
      display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px;
    }
    @media (min-width: 520px) { .weather-days { grid-template-columns: repeat(4, minmax(0, 1fr)); } }
    @media (min-width: 880px) { .weather-days { grid-template-columns: repeat(7, minmax(0, 1fr)); } }
    .w-day {
      background: var(--input-bg); border: 1px solid var(--border); border-radius: 14px;
      padding: 10px 8px; text-align: center; display: flex; flex-direction: column; gap: 4px;
      font-variant-numeric: tabular-nums;
    }
    .w-day-name { font-size: 0.76rem; font-weight: 700; color: var(--text); text-transform: capitalize; }
    .w-day-ico { font-size: 1.35rem; line-height: 1.2; }
    .w-day-desc { font-size: 0.68rem; color: var(--muted); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
    .w-day-temp { font-size: 0.8rem; font-weight: 700; }
    .w-day-rain { font-size: 0.68rem; color: var(--cyan); font-weight: 600; }

    .tanks-grid { display: grid; grid-template-columns: 1fr; gap: 12px; }
    @media (min-width: 680px) { .tanks-grid { grid-template-columns: repeat(2, 1fr); } }
    .tank-card {
      background: var(--card); border: 1px solid var(--border); border-radius: var(--radius-lg);
      padding: 16px; display: flex; gap: 16px; align-items: center; box-shadow: var(--shadow);
    }
    .tank-card.danger { border-color: var(--red); }
    .tank-visual {
      width: 62px; height: 124px; border-radius: 16px; background: var(--input-bg);
      border: 2px solid var(--border-strong); position: relative; overflow: hidden; flex-shrink: 0;
    }
    .tank-water {
      position: absolute; left: 0; right: 0; bottom: 0; height: 0%;
      background: linear-gradient(180deg, #38bdf8 0%, #0284c7 100%);
      transition: height .5s cubic-bezier(.4,0,.2,1);
    }
    .tank-water.low { background: linear-gradient(180deg, #f87171 0%, #dc2626 100%); }
    .tank-line {
      position: absolute; left: 0; right: 0; border-top: 1.5px dashed; z-index: 2; pointer-events: none;
    }
    .tank-line.min { border-color: rgba(239, 68, 68, 0.85); }
    .tank-line.max { border-color: rgba(245, 158, 11, 0.85); }
    .tank-info { flex: 1; min-width: 0; }
    .tank-head { display: flex; justify-content: space-between; align-items: center; gap: 6px; margin-bottom: 4px; }
    .tank-name { font-size: 0.96rem; font-weight: 700; margin: 0; }
    .tank-reading { display: flex; align-items: baseline; gap: 8px; margin: 4px 0 8px; }
    .tank-cm { font-size: 1.65rem; font-weight: 800; font-variant-numeric: tabular-nums; }
    .tank-pct { font-size: 0.9rem; font-weight: 700; color: var(--cyan); }
    .tank-specs {
      display: grid; grid-template-columns: repeat(2, 1fr); gap: 4px 10px;
      font-size: 0.74rem; color: var(--muted); background: var(--input-bg);
      padding: 8px 10px; border-radius: 10px; font-variant-numeric: tabular-nums;
    }

    .ctrl-grid { display: grid; grid-template-columns: 1fr; gap: 10px; }
    @media (min-width: 640px) { .ctrl-grid { grid-template-columns: repeat(2, 1fr); } }
    @media (min-width: 960px) { .ctrl-grid { grid-template-columns: repeat(3, 1fr); } }

    .sw-card {
      background: var(--card); border: 1px solid var(--border); border-radius: 18px;
      padding: 14px 16px; display: flex; align-items: center; justify-content: space-between;
      gap: 12px; cursor: pointer; transition: all .18s ease; text-align: left; width: 100%;
      color: var(--text); font-family: inherit; box-shadow: var(--shadow);
    }
    .sw-card:hover:not(:disabled) { background: var(--card-hover); }
    .sw-card:active:not(:disabled) { transform: scale(0.985); }
    .sw-card.on { border-color: rgba(16, 185, 129, 0.5); background: var(--emerald-soft); }
    .sw-card.locked { opacity: 0.65; border-color: rgba(239, 68, 68, 0.45); cursor: not-allowed; }
    .sw-left { display: flex; align-items: center; gap: 12px; min-width: 0; }
    .sw-ico {
      width: 40px; height: 40px; border-radius: 12px; background: var(--input-bg);
      color: var(--muted); display: flex; align-items: center; justify-content: center; flex-shrink: 0;
      transition: all .2s;
    }
    .sw-card.on .sw-ico { background: var(--emerald); color: #fff; }
    .sw-card.locked .sw-ico { background: var(--red-soft); color: var(--red); }
    .sw-title { font-size: 0.92rem; font-weight: 700; display: block; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
    .sw-sub { font-size: 0.74rem; color: var(--muted); display: block; margin-top: 2px; }
    .sw-card.locked .sw-sub { color: var(--red); font-weight: 600; }

    .switch-pill {
      width: 46px; height: 26px; border-radius: 999px; background: rgba(148,163,184,0.32);
      position: relative; flex-shrink: 0; transition: background .22s;
    }
    .switch-pill::after {
      content: ""; position: absolute; top: 3px; left: 3px; width: 20px; height: 20px;
      border-radius: 50%; background: #fff; transition: transform .22s cubic-bezier(.4,0,.2,1);
      box-shadow: 0 2px 5px rgba(0,0,0,0.25);
    }
    .sw-card.on .switch-pill, .inline-sw.on .switch-pill { background: var(--emerald); }
    .sw-card.on .switch-pill::after, .inline-sw.on .switch-pill::after { transform: translateX(20px); }

    @keyframes spin { to { transform: rotate(360deg); } }
    .spin-on { animation: spin 1.8s linear infinite; }

    .panels-grid { display: grid; grid-template-columns: 1fr; gap: 14px; }
    @media (min-width: 800px) { .panels-grid.two-col { grid-template-columns: repeat(2, 1fr); align-items: start; } }

    .panel {
      background: var(--card); border: 1px solid var(--border); border-radius: var(--radius-lg);
      padding: 18px; box-shadow: var(--shadow); backdrop-filter: blur(18px);
    }
    .panel-head { display: flex; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 8px; flex-wrap: wrap; }
    .panel-title { font-size: 1.02rem; font-weight: 700; margin: 0; display: flex; align-items: center; gap: 8px; }
    .panel-desc { font-size: 0.8rem; color: var(--muted); margin: 0 0 14px; }

    .inline-sw {
      display: inline-flex; align-items: center; gap: 8px; background: none; border: none;
      color: var(--text); font-size: 0.8rem; font-weight: 700; cursor: pointer; padding: 0; font-family: inherit;
    }

    .form-row { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 10px; margin-bottom: 12px; }
    .field { display: flex; flex-direction: column; gap: 5px; }
    .field label { font-size: 0.76rem; font-weight: 600; color: var(--muted); }
    .input-wrap { position: relative; display: flex; align-items: center; }
    .field input, .field select {
      width: 100%; background: var(--input-bg); border: 1px solid var(--border);
      color: var(--text); padding: 10px 12px; min-height: 42px; border-radius: var(--radius-sm);
      font-size: 0.92rem; font-family: inherit; outline: none; transition: border-color .2s;
    }
    .field input:focus, .field select:focus { border-color: var(--cyan); }
    .eye-btn {
      position: absolute; right: 8px; background: none; border: none; color: var(--muted);
      cursor: pointer; padding: 6px; display: flex;
    }

    .btn-primary, .btn-sec, .btn-danger {
      border: none; border-radius: var(--radius-sm); padding: 11px 16px; min-height: 42px;
      font-size: 0.88rem; font-weight: 700; font-family: inherit; cursor: pointer;
      display: inline-flex; align-items: center; justify-content: center; gap: 8px;
      transition: transform .12s, opacity .2s;
    }
    .btn-primary { width: 100%; background: linear-gradient(135deg, var(--emerald), #059669); color: #fff; }
    .btn-sec { background: var(--input-bg); border: 1px solid var(--border-strong); color: var(--text); }
    .btn-danger { background: var(--red); color: #fff; }
    .btn-primary:active, .btn-sec:active, .btn-danger:active { transform: scale(0.98); }
    .btn-group { display: flex; gap: 8px; flex-wrap: wrap; }

    .sub-box {
      background: var(--input-bg); border: 1px solid var(--border);
      border-radius: 14px; padding: 12px; margin-bottom: 12px;
    }
    .sub-box-title { font-size: 0.84rem; font-weight: 700; margin: 0 0 10px; color: var(--cyan); }

    .estop-banner {
      background: linear-gradient(135deg, rgba(239,68,68,.20), rgba(185,28,28,.12));
      border: 1.5px solid rgba(239,68,68,.5); border-radius: var(--radius-lg);
      padding: 18px; margin-bottom: 14px; display: flex; flex-wrap: wrap;
      align-items: center; justify-content: space-between; gap: 14px;
    }
    .estop-btn {
      background: var(--red); color: #fff; border: none; border-radius: 14px;
      padding: 14px 22px; font-size: 0.95rem; font-weight: 800; cursor: pointer;
      box-shadow: 0 8px 20px rgba(239,68,68,0.35); letter-spacing: 0.02em; font-family: inherit;
    }
    .estop-btn.active { background: var(--emerald); box-shadow: 0 8px 20px rgba(16,185,129,0.35); }

    .diag-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 8px; margin-bottom: 12px; }
    .diag-item {
      background: var(--input-bg); border: 1px solid var(--border); border-radius: 12px;
      padding: 10px 12px; display: flex; align-items: center; justify-content: space-between;
      font-size: 0.82rem; font-weight: 600;
    }
    .status-dot {
      padding: 3px 9px; border-radius: 999px; font-size: 0.72rem; font-weight: 700;
      background: var(--emerald-soft); color: var(--emerald);
    }
    .status-dot.err { background: var(--red-soft); color: var(--red); }

    .emerg-actions { display: grid; grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); gap: 10px; }
    .act-tile {
      background: var(--input-bg); border: 1px solid var(--border-strong); color: var(--text);
      border-radius: 14px; padding: 12px 14px; font-size: 0.83rem; font-weight: 700;
      cursor: pointer; text-align: left; display: flex; justify-content: space-between; align-items: center;
      font-family: inherit; transition: all .15s;
    }
    .act-tile.active { background: var(--amber-soft); border-color: var(--amber); color: var(--amber); }
    .act-tile.blue-on { background: var(--cyan-soft); border-color: var(--cyan); color: var(--cyan); }

    .item-list { display: flex; flex-direction: column; gap: 8px; margin-bottom: 14px; }
    .list-row {
      background: var(--input-bg); border: 1px solid var(--border); border-radius: 12px;
      padding: 10px 12px; display: flex; justify-content: space-between; align-items: center; gap: 8px;
    }
    .list-meta { font-size: 0.75rem; color: var(--muted); }
    .mini-btns { display: flex; gap: 4px; }
    .m-btn {
      background: var(--card); border: 1px solid var(--border); color: var(--text);
      border-radius: 8px; width: 32px; height: 32px; cursor: pointer; font-size: 0.8rem;
      display: inline-flex; align-items: center; justify-content: center;
    }
    .m-btn.del { color: var(--red); border-color: rgba(239,68,68,.3); }

    .modal-backdrop {
      display: none; position: fixed; inset: 0; background: rgba(0,0,0,0.65);
      backdrop-filter: blur(6px); z-index: 120; align-items: center; justify-content: center; padding: 16px;
    }
    .modal-backdrop.open { display: flex; }
    .modal-card {
      background: var(--card-solid); border: 1px solid var(--border-strong);
      border-radius: 22px; padding: 20px; width: 100%; max-width: 420px;
      box-shadow: 0 20px 50px rgba(0,0,0,0.5);
    }

    .toast {
      position: fixed; left: 50%; top: 18px; transform: translate(-50%, -20px);
      background: var(--card-solid); color: var(--text); border: 1px solid var(--emerald);
      padding: 10px 18px; border-radius: 999px; font-size: 0.84rem; font-weight: 700;
      box-shadow: 0 10px 30px rgba(0,0,0,0.4); opacity: 0; pointer-events: none;
      transition: all .25s ease; z-index: 200; display: flex; align-items: center; gap: 8px;
    }
    .toast.show { opacity: 1; transform: translate(-50%, 0); }
    .toast.err { border-color: var(--red); color: var(--red); }
  </style>
</head>
<body>
  <div id="toast" class="toast"></div>

  <div class="app">
    <header class="topbar">
      <div class="brand">
        <div class="brand-logo">
          <svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M11 20A7 7 0 0 1 9.8 6.1C15.5 5 17 4.48 19 2c1 2 2 4.18 2 8 0 5.5-4.78 10-10 10Z"/><path d="M2 21c0-3 1.85-5.36 5.08-6C9.5 14.52 12 13 13 12"/></svg>
        </div>
        <div>
          <h1 class="brand-title">Serra Smart</h1>
          <div class="brand-sub">
            <span id="conn-dot" class="live-dot"></span>
            <span id="conn-text">Connessione...</span>
            <span>·</span>
            <span id="clock-pill">--/-- --:--</span>
          </div>
        </div>
      </div>

      <div class="topbar-right">
        <span id="mode-pill" class="chip ok">Automatica</span>
        <button class="icon-btn" onclick="toggleTheme()" title="Cambia tema Chiaro/Scuro" aria-label="Tema">
          <svg id="theme-ico" width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="4"/><path d="M12 2v2"/><path d="M12 20v2"/><path d="m4.93 4.93 1.41 1.41"/><path d="m17.66 17.66 1.41 1.41"/><path d="M2 12h2"/><path d="M20 12h2"/><path d="m6.34 17.66-1.41 1.41"/><path d="m19.07 4.93-1.41 1.41"/></svg>
        </button>
      </div>
    </header>

    <nav class="desktop-tabs">
      <button class="d-tab active" data-tab="home" onclick="switchTab('home')">
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="3" width="7" height="9" rx="2"/><rect x="14" y="3" width="7" height="5" rx="2"/><rect x="14" y="12" width="7" height="9" rx="2"/><rect x="3" y="16" width="7" height="5" rx="2"/></svg>
        Panoramica &amp; Controlli
      </button>
      <button class="d-tab" data-tab="auto" onclick="switchTab('auto')">
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M12 2v4"/><path d="M12 18v4"/><path d="m4.93 4.93 2.83 2.83"/><path d="m16.24 16.24 2.83 2.83"/><path d="M2 12h4"/><path d="M18 12h4"/></svg>
        Automazioni &amp; Soglie
      </button>
      <button class="d-tab" data-tab="sec" onclick="switchTab('sec')">
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 22s8-4 8-10V5l-8-3-8 3v7c0 6 8 10 8 10z"/></svg>
        Sicurezza &amp; Guasti
        <span class="nav-badge sec-badge">0</span>
      </button>
      <button class="d-tab" data-tab="sys" onclick="switchTab('sys')">
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M1.42 9a16 16 0 0 1 21.16 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><circle cx="12" cy="20" r="1"/></svg>
        Wi-Fi &amp; Moduli Extra
      </button>
    </nav>

    <div id="alerts-wrap" class="alerts-wrap"></div>

    <div id="device-lock-banner" class="alert-item warn" style="display:flex;margin-bottom:16px;">
      <div class="alert-left">
        <span>&#128274;</span>
        <span id="device-lock-text">Modalita sola lettura: inserisci la seconda password per abilitare i comandi su questo dispositivo.</span>
      </div>
      <div style="display:flex;gap:8px;flex-wrap:wrap;">
        <button id="btn-unlock-device" type="button" class="alert-btn" onclick="apriModalSblocco()">Abilita dispositivo</button>
        <button id="btn-lock-device" type="button" class="alert-btn" style="display:none;" onclick="bloccaDispositivo()">Blocca</button>
      </div>
    </div>

    <div class="weather-card" style="margin-bottom:16px;">
      <div class="weather-top">
        <div class="weather-now">
          <div id="w-now-ico" class="weather-ico-big">⛅</div>
          <div>
            <div class="weather-temp-big"><span id="w-now-temp">--</span><span class="b-unit">°C</span></div>
            <div class="weather-loc" id="w-loc-info">Copertino (73043)</div>
          </div>
        </div>
        <div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;">
          <button id="btn-w-mode" class="chip ok" style="cursor:pointer;" onclick="toggleModalitaMeteo()">Localita: Copertino (73043)</button>
          <button class="btn-sec" style="padding:6px 10px;min-height:30px;font-size:0.75rem;" onclick="apriBoxMeteoManuale()">Imposta Manuale</button>
          <button class="sec-link" onclick="caricaMeteoPosizione(true)">Aggiorna</button>
        </div>
      </div>

      <div id="w-manual-box" class="sub-box" style="display:none;margin-bottom:12px;">
        <div class="sub-box-title">Posizione Meteo Manuale (resta salvata)</div>
        <div class="form-row" style="margin-bottom:8px;">
          <div class="field" style="grid-column: 1 / -1;">
            <label for="w-city-input">Cerca Citta / Comune (es. Roma, Milano, Bologna)</label>
            <div style="display:flex;gap:8px;">
              <input type="text" id="w-city-input" placeholder="Scrivi nome citta o localita...">
              <button type="button" class="btn-sec" onclick="cercaCittaMeteo()">Cerca</button>
            </div>
          </div>
        </div>
        <div class="form-row">
          <div class="field">
            <label for="w-manual-name">Etichetta Luogo</label>
            <input type="text" id="w-manual-name" placeholder="Es. Serra Casa">
          </div>
          <div class="field">
            <label for="w-manual-lat">Latitudine</label>
            <input type="number" id="w-manual-lat" step="0.0001" min="-90" max="90" placeholder="45.4642">
          </div>
          <div class="field">
            <label for="w-manual-lon">Longitudine</label>
            <input type="number" id="w-manual-lon" step="0.0001" min="-180" max="180" placeholder="9.1900">
          </div>
        </div>
        <div class="btn-group">
          <button type="button" class="btn-primary" style="flex:2;" onclick="salvaPosizioneMeteoManuale()">Salva e Blocca su Manuale</button>
          <button type="button" class="btn-sec" style="flex:1;" onclick="usaPosizioneAutomatica()">Torna Copertino</button>
        </div>
      </div>

      <div id="w-days-grid" class="weather-days">
        <div class="w-day"><span class="w-day-name">Caricamento...</span></div>
      </div>
    </div>

    <section id="tab-home" class="tab-pane active">
      <div class="sec-head"><h2 class="sec-title">Clima, Suolo &amp; Energia</h2></div>
      <div class="bento-4">
        <div class="b-card" id="card-temp">
          <div class="b-top">
            <span class="b-label">Temperatura</span>
            <div class="b-icon temp"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M14 4v10.54a4 4 0 1 1-4 0V4a2 2 0 0 1 4 0Z"/></svg></div>
          </div>
          <div>
            <div class="b-val"><span id="val-temp">--</span><span class="b-unit">°C</span></div>
            <div class="prog-track"><div id="bar-temp" class="prog-fill" style="width:0%;background:var(--amber);"></div></div>
            <div class="b-sub" id="sub-temp">Ventola: -- °C · Max: -- °C</div>
          </div>
        </div>

        <div class="b-card" id="card-hum">
          <div class="b-top">
            <span class="b-label">Umidita Aria</span>
            <div class="b-icon hum"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M12 2.69l5.66 5.66a8 8 0 1 1-11.31 0z"/></svg></div>
          </div>
          <div>
            <div class="b-val"><span id="val-hum">--</span><span class="b-unit">%</span></div>
            <div class="prog-track"><div id="bar-hum" class="prog-fill" style="width:0%;background:var(--cyan);"></div></div>
            <div class="b-sub" id="sub-hum">Soglia ventola: -- %</div>
          </div>
        </div>

        <div class="b-card" id="card-soil">
          <div class="b-top">
            <span class="b-label">Umidita Terreno</span>
            <div class="b-icon soil"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M7 20h10"/><path d="M10 20c5.5-2.5.8-6.4 3-10"/><path d="M9.5 9.4c1.1.8 1.8 2.2 2.3 3.7-2 .4-3.5.4-4.8-.3-1.2-.6-2.3-1.9-3-4.2 2.8-.5 4.4 0 5.5.8z"/><path d="M14.1 6a7 7 0 0 0-1.1 4c1.9-.1 3.3-.6 4.3-1.4 1-1 1.6-2.3 1.7-4.6-2.7.1-4 1-4.9 2z"/></svg></div>
          </div>
          <div>
            <div class="b-val"><span id="val-soil">--</span><span class="b-unit">%</span></div>
            <div class="prog-track"><div id="bar-soil" class="prog-fill" style="width:0%;background:var(--emerald);"></div></div>
            <div class="b-sub" id="sub-soil">Irrigazione auto: OFF</div>
          </div>
        </div>

        <div class="b-card" id="card-bat">
          <div class="b-top">
            <span class="b-label">Batteria Aux</span>
            <div class="b-icon bat"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><rect x="2" y="7" width="16" height="10" rx="2"/><line x1="22" y1="11" x2="22" y2="13"/><path d="M11 10l-2 2h3l-2 2"/></svg></div>
          </div>
          <div>
            <div class="b-val"><span id="val-bat">--</span><span class="b-unit">%</span></div>
            <div class="prog-track"><div id="bar-bat" class="prog-fill" style="width:0%;background:var(--emerald);"></div></div>
            <div class="b-sub" id="sub-bat">-- V · Standby</div>
          </div>
        </div>
      </div>

      <div id="home-extra-sns-wrap" style="display:none;">
        <div class="sec-head">
          <h2 class="sec-title">Sensori Aggiuntivi</h2>
          <button class="sec-link" onclick="switchTab('sys')">Gestisci &rarr;</button>
        </div>
        <div id="home-extra-sns" class="bento-4"></div>
      </div>

      <div class="sec-head">
        <h2 class="sec-title">Livello Cisterne</h2>
        <button class="sec-link" onclick="switchTab('auto')">Configura soglie &rarr;</button>
      </div>
      <div class="tanks-grid">
        <div class="tank-card" id="card-c1">
          <div class="tank-visual" title="Tacca rossa = Min, Tacca ambra = Max">
            <div id="tank-max-c1" class="tank-line max" style="bottom:96%;"></div>
            <div id="tank-min-c1" class="tank-line min" style="bottom:20%;"></div>
            <div id="tank-fill-c1" class="tank-water" style="height:0%;"></div>
          </div>
          <div class="tank-info">
            <div class="tank-head">
              <h3 class="tank-name">Cisterna 1 · Principale</h3>
              <span id="badge-c1" class="chip ok" style="padding:4px 9px;font-size:0.7rem;">OK</span>
            </div>
            <div class="tank-reading">
              <span class="tank-cm"><span id="val-c1">--</span> cm</span>
              <span class="tank-pct" id="pct-c1">--%</span>
            </div>
            <div class="tank-specs" id="meta-c1">
              <span>Cap: -- cm</span><span>Min: -- cm</span>
              <span>Pompa 1: &gt;--</span><span>Max: -- cm</span>
            </div>
          </div>
        </div>

        <div class="tank-card" id="card-c2">
          <div class="tank-visual" title="Tacca rossa = Min, Tacca ambra = Max">
            <div id="tank-max-c2" class="tank-line max" style="bottom:96%;"></div>
            <div id="tank-min-c2" class="tank-line min" style="bottom:20%;"></div>
            <div id="tank-fill-c2" class="tank-water" style="height:0%;"></div>
          </div>
          <div class="tank-info">
            <div class="tank-head">
              <h3 class="tank-name">Cisterna 2 · Riserva</h3>
              <span id="badge-c2" class="chip ok" style="padding:4px 9px;font-size:0.7rem;">OK</span>
            </div>
            <div class="tank-reading">
              <span class="tank-cm"><span id="val-c2">--</span> cm</span>
              <span class="tank-pct" id="pct-c2">--%</span>
            </div>
            <div class="tank-specs" id="meta-c2">
              <span>Cap: -- cm</span><span>Min: -- cm</span>
              <span>Avvio: -- cm</span><span>Max: -- cm</span>
            </div>
          </div>
        </div>
      </div>

      <div class="sec-head">
        <h2 class="sec-title">Controlli Attuatori</h2>
        <button class="sec-link" onclick="switchTab('sys')">+ Aggiungi rele</button>
      </div>
      <div class="ctrl-grid">
        <button id="btn-pompa" class="sw-card" onclick="toggle('pompa')">
          <div class="sw-left">
            <div class="sw-ico"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M12 2.69l5.66 5.66a8 8 0 1 1-11.31 0z"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title" id="lbl-pompa">Pompa 1 · Irrigazione</span>
              <span class="sw-sub" id="sub-pompa">Spenta</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>

        <button id="btn-pompa2" class="sw-card" onclick="toggle('pompa2')">
          <div class="sw-left">
            <div class="sw-ico"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M3 12h18"/><path d="m15 6 6 6-6 6"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title">Pompa 2 · Cisterna 1</span>
              <span class="sw-sub" id="sub-pompa2">Spenta</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>

        <button id="btn-travaso" class="sw-card" onclick="toggle('travaso')">
          <div class="sw-left">
            <div class="sw-ico"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="m17 2 4 4-4 4"/><path d="M3 11v-1a4 4 0 0 1 4-4h14"/><path d="m7 22-4-4 4-4"/><path d="M21 13v1a4 4 0 0 1-4 4H3"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title">Pompa Travaso (C2 &rarr; C1)</span>
              <span class="sw-sub" id="sub-travaso">Spenta</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>

        <button id="btn-autotravaso" class="sw-card" onclick="toggle('autotravaso')">
          <div class="sw-left">
            <div class="sw-ico"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M21 12a9 9 0 0 0-9-9 9.75 9.75 0 0 0-6.74 2.74L3 8"/><path d="M3 3v5h5"/><path d="M3 12a9 9 0 0 0 9 9 9.75 9.75 0 0 0 6.74-2.74L21 16"/><path d="M16 16h5v5"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title">Travaso Automatico</span>
              <span class="sw-sub" id="sub-autotravaso">Attivo</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>

        <button id="btn-luce" class="sw-card" onclick="toggle('luce')">
          <div class="sw-left">
            <div class="sw-ico"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><circle cx="12" cy="12" r="4"/><path d="M12 2v2"/><path d="M12 20v2"/><path d="m4.93 4.93 1.41 1.41"/><path d="m17.66 17.66 1.41 1.41"/><path d="M2 12h2"/><path d="M20 12h2"/><path d="m6.34 17.66-1.41 1.41"/><path d="m19.07 4.93-1.41 1.41"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title">Luce Crescita</span>
              <span class="sw-sub" id="sub-luce">Spenta</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>

        <button id="btn-ventola" class="sw-card" onclick="toggle('ventola')">
          <div class="sw-left">
            <div class="sw-ico"><svg id="ico-ventola" width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M10.827 16.379a6.082 6.082 0 0 1-8.618-7.002l5.412 1.45a6.082 6.082 0 0 1 7.002-8.618l-1.45 5.412a6.082 6.082 0 0 1 8.618 7.002l-5.412-1.45a6.082 6.082 0 0 1-7.002 8.618l1.45-5.412Z"/><circle cx="12" cy="12" r="2"/></svg></div>
            <div style="min-width:0;">
              <span class="sw-title">Ventola Ricircolo</span>
              <span class="sw-sub" id="sub-ventola">Spenta</span>
            </div>
          </div>
          <div class="switch-pill"></div>
        </button>
      </div>

      <div id="home-extra-btns" class="ctrl-grid" style="margin-top:10px;"></div>
    </section>

    <section id="tab-auto" class="tab-pane">
      <div class="panels-grid two-col">
        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Irrigazione Auto Terreno</h3>
            <button id="btn-soil-auto" class="inline-sw" onclick="toggleSoilAuto()">
              <span id="lbl-soil-auto">OFF</span>
              <span class="switch-pill"></span>
            </button>
          </div>
          <p class="panel-desc" id="soil-pause-info">Controlla ogni 50 min: se bassa, avvia la pompa per 2 min, rifa la lettura e attende 4 ore.</p>
          <div class="form-row">
            <div class="field">
              <label for="soil-intervallo-min">Lettura Ogni (min)</label>
              <input type="number" id="soil-intervallo-min" class="track-dirty" step="1" min="1" max="1440" value="50">
            </div>
            <div class="field">
              <label for="soil-durata-min">Pompa Accesa (min)</label>
              <input type="number" id="soil-durata-min" class="track-dirty" step="0.5" min="0.5" max="120" value="2.0">
            </div>
          </div>
          <div class="form-row">
            <div class="field">
              <label for="soil-target">Umidita Target (%)</label>
              <input type="number" id="soil-target" class="track-dirty" step="1" min="5" max="100" value="60">
            </div>
            <div class="field">
              <label for="soil-pausa-ore">Pausa Dopo Ciclo (ore)</label>
              <input type="number" id="soil-pausa-ore" class="track-dirty" step="0.5" min="0.5" max="72" value="4.0">
            </div>
          </div>
          <div class="btn-group">
            <button class="btn-primary" style="flex:2;" onclick="salvaSoilTarget()">Salva Irrigazione Terreno</button>
            <button class="btn-sec" style="flex:1;" onclick="leggiSoilOra()">Rileggi Ora</button>
          </div>
        </div>

        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Clima &amp; Ventola Automatica</h3>
            <span class="chip ok" style="font-size:0.72rem;">Attiva su DHT11</span>
          </div>
          <p class="panel-desc">Accende automaticamente la ventola quando temperatura o umidita superano le soglie impostate.</p>
          <div class="form-row">
            <div class="field">
              <label for="soglia-temp">Soglia Temperatura (°C)</label>
              <input type="number" id="soglia-temp" class="track-dirty" step="0.5" min="5" max="60" value="28.0">
            </div>
            <div class="field">
              <label for="soglia-hum">Soglia Umidita Aria (%)</label>
              <input type="number" id="soglia-hum" class="track-dirty" step="1" min="10" max="100" value="75">
            </div>
          </div>
          <button class="btn-primary" onclick="salvaSoglie()">Salva Soglie Clima</button>
        </div>

        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Sospensione Notturna (NTP)</h3>
            <button id="btn-notte-auto" class="inline-sw" onclick="toggleNotteAuto()">
              <span id="lbl-notte-auto">OFF</span>
              <span class="switch-pill"></span>
            </button>
          </div>
          <p class="panel-desc" id="notte-info">Mette in pausa carichi e automazioni durante le ore notturne.</p>
          <div class="form-row">
            <div class="field">
              <label for="notte-inizio">Ora Inizio (0–23)</label>
              <input type="number" id="notte-inizio" class="track-dirty" min="0" max="23" step="1" value="22">
            </div>
            <div class="field">
              <label for="notte-fine">Ora Fine (0–23)</label>
              <input type="number" id="notte-fine" class="track-dirty" min="0" max="23" step="1" value="6">
            </div>
          </div>
          <div class="btn-group">
            <button class="btn-primary" style="flex:2;" onclick="salvaNotteCfg()">Salva Fascia Oraria</button>
            <button class="btn-sec" style="flex:1;" onclick="resetNotteBase()">24h Sempre</button>
          </div>
        </div>

        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Geometria Cisterne &amp; Soglie (cm)</h3>
            <button class="btn-sec" style="padding:6px 10px;min-height:30px;font-size:0.75rem;" onclick="resetCisterneCfg()">Reset Default</button>
          </div>
          <p class="panel-desc">Regola l'altezza dei serbatoi e le quote di blocco/avvio automatico delle pompe.</p>

          <div class="sub-box">
            <div class="sub-box-title">Cisterna 1 · Principale</div>
            <div class="form-row" style="margin-bottom:0;">
              <div class="field"><label for="c1-alt">Altezza Cisterna(cm)</label><input type="number" id="c1-alt" class="track-dirty" step="0.5" min="5" max="400" value="50.0"></div>
              <div class="field"><label for="c1-min">Stop pompa1(min) </label><input type="number" id="c1-min" class="track-dirty" step="0.5" min="0" max="395" value="10.0"></div>
              <div class="field"><label for="c1-alta">Avvio Pompa(cm) </label><input type="number" id="c1-alta" class="track-dirty" step="0.5" min="1" max="400" value="45.0"></div>
              <div class="field"><label for="c1-max">Max C1</label><input type="number" id="c1-max" class="track-dirty" step="0.5" min="1" max="400" value="48.0"></div>
            </div>
          </div>

          <div class="sub-box">
            <div class="sub-box-title">Cisterna 2 · Arrivo / Riserva</div>
            <div class="form-row" style="margin-bottom:0;">
              <div class="field"><label for="c2-alt">Altezza Cisterna(cm)</label><input type="number" id="c2-alt" class="track-dirty" step="0.5" min="5" max="400" value="50.0"></div>
              <div class="field"><label for="c2-min">Stop pompa2(min)</label><input type="number" id="c2-min" class="track-dirty" step="0.5" min="0" max="395" value="10.0"></div>
              <div class="field"><label for="c2-avvio">Avvio Pompa(cm)</label><input type="number" id="c2-avvio" class="track-dirty" step="0.5" min="1" max="400" value="20.0"></div>
              <div class="field"><label for="c2-max">Max Stop P1 (Piena)</label><input type="number" id="c2-max" class="track-dirty" step="0.5" min="1" max="400" value="48.0"></div>
            </div>
          </div>

          <button class="btn-primary" onclick="salvaCisterneCfg()">Salva Parametri Cisterne</button>
        </div>
      </div>
    </section>
    <section id="tab-sec" class="tab-pane">
      <div class="estop-banner">
        <div>
          <h3 style="margin:0 0 4px;font-size:1.08rem;">Arresto Immediato di Emergenza</h3>
          <div style="font-size:0.82rem;color:var(--muted);" id="estop-desc">Stacca immediatamente tutte le pompe, luci, ventole e uscite ausiliarie.</div>
        </div>
        <button id="btn-emerg-stop" class="estop-btn" onclick="comandoEmergenza('stop')">BLOCCA TUTTE LE USCITE</button>
      </div>

      <div class="panels-grid two-col">
        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Diagnostica Hardware Live</h3>
            <button class="btn-sec" style="padding:6px 12px;min-height:32px;font-size:0.76rem;" onclick="comandoEmergenza('reset-guasti')">Reset Guasti</button>
          </div>
          <p class="panel-desc" id="crit-summary">Controllo integrita sensori e protezioni elettriche.</p>

          <div class="diag-grid">
            <div class="diag-item"><span>Sensore DHT11</span><span id="dg-clima" class="status-dot">OK</span></div>
            <div class="diag-item"><span>Ultrasuoni C1</span><span id="dg-us1" class="status-dot">OK</span></div>
            <div class="diag-item"><span>Ultrasuoni C2</span><span id="dg-us2" class="status-dot">OK</span></div>
            <div class="diag-item"><span>Linea Batteria</span><span id="dg-bat" class="status-dot">OK</span></div>
            <div class="diag-item"><span>Anti-Ciclo Rele</span><span id="dg-ciclo" class="status-dot">OK</span></div>
            <div class="diag-item"><span>Cut-Off Tensione</span><span id="dg-cutoff" class="status-dot">OK</span></div>
          </div>

          <div class="sub-box" style="margin-bottom:0;">
            <div class="sub-box-title">Soglie Critiche di Sicurezza</div>
            <div class="form-row">
              <div class="field">
                <label for="soglia-surriscaldamento">Allarme Calore (°C)</label>
                <input type="number" id="soglia-surriscaldamento" class="track-dirty" step="0.5" min="25" max="75" value="40.0">
              </div>
              <div class="field">
                <label for="tensione-cutoff">Cut-Off Batteria (V)</label>
                <input type="number" id="tensione-cutoff" class="track-dirty" step="0.05" min="2.50" max="4.50" value="3.25">
              </div>
            </div>
            <button class="btn-primary" onclick="salvaEmergSoglie()">Salva Soglie Protezione</button>
          </div>
        </div>

        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Gestione Batteria &amp; Forzature</h3>
            <button id="btn-emerg-mode" class="chip ok" style="cursor:pointer;" onclick="toggleEmergMode()">Modalita: Autonoma</button>
          </div>
          <p class="panel-desc">Comandi diretti per alimentare la linea d'emergenza o forzare manualmente gli attuatori.</p>

          <div class="emerg-actions">
            <button id="btn-emerg-bat" class="act-tile" onclick="comandoEmergenza('batteria')">
              <span>Batteria Ausiliaria</span><strong id="st-em-bat">OFF</strong>
            </button>
            <button id="btn-auto-bat" class="act-tile" onclick="comandoEmergenza('auto-batteria')">
              <span>Auto-Batteria su Guasto</span><strong id="st-auto-bat">ON</strong>
            </button>
            <button id="btn-emerg-bypass" class="act-tile" onclick="comandoEmergenza('bypass')">
              <span>Bypass Blocchi Sicurezza</span><strong id="st-em-byp">OFF</strong>
            </button>
            <button id="btn-emerg-calore" class="act-tile" onclick="comandoEmergenza('ventilazione-emergenza')">
              <span>Ventola Anti-Calore</span><strong id="st-em-vent">AVVIA</strong>
            </button>
            <button class="act-tile" onclick="comandoEmergenza('forza-travaso')">
              <span>Forza Travaso C2 &rarr; C1</span><strong>ESEGUI</strong>
            </button>
            <button class="act-tile" onclick="comandoEmergenza('svuota-c1')">
              <span>Forza Pompa 2 (Svuota C1)</span><strong>ESEGUI</strong>
            </button>
          </div>
        </div>
      </div>
    </section>

    <section id="tab-sys" class="tab-pane">
      <div class="panels-grid two-col">
        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Connessione Wi-Fi</h3>
            <span id="wifi-badge" class="chip ok" style="font-size:0.72rem;">Connesso</span>
          </div>
          <p class="panel-desc" id="wifi-current-info">SSID: -- · IP: --</p>
          <div class="form-row">
            <div class="field">
              <label for="wifi-ssid">Nome Rete Wi-Fi (SSID)</label>
              <input type="text" id="wifi-ssid" class="track-dirty" maxlength="32" placeholder="Es. CasaFibra">
            </div>
            <div class="field">
              <label for="wifi-pass">Password Wi-Fi</label>
              <div class="input-wrap">
                <input type="password" id="wifi-pass" class="track-dirty" maxlength="64" placeholder="Inserisci password" style="padding-right:38px;">
                <button type="button" class="eye-btn" onclick="togglePass()" aria-label="Mostra password">
                  <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M2 12s3-7 10-7 10 7 10 7-3 7-10 7-10-7-10-7Z"/><circle cx="12" cy="12" r="3"/></svg>
                </button>
              </div>
            </div>
          </div>
          <div class="btn-group">
            <button class="btn-primary" style="flex:2;" onclick="salvaWifi()">Salva e Connetti Wi-Fi</button>
            <button class="btn-sec" style="flex:1;" onclick="scaricaPaginaHtml()" title="Scarica il file HTML per aprirlo da altro telefono">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><polyline points="7 10 12 15 17 10"/><line x1="12" y1="15" x2="12" y2="3"/></svg>
              Scarica HTML
            </button>
          </div>
        </div>

        <div class="panel">
          <div class="panel-head">
            <h3 class="panel-title">Attuatori / Rele Aggiuntivi</h3>
            <span class="chip" id="cnt-btn-extra" style="font-size:0.72rem;">0 / 8</span>
          </div>
          <p class="panel-desc">Aggiungi uscite GPIO personalizzate (es. nebulizzatore, elettrovalvola, riscaldatore).</p>
          <div id="sys-btn-list" class="item-list"></div>

          <div class="sub-box" style="margin-bottom:0;">
            <div class="sub-box-title">+ Nuovo Attuatore GPIO</div>
            <div class="form-row">
              <div class="field"><label for="nuovo-nome">Nome Modulo</label><input type="text" id="nuovo-nome" maxlength="28" placeholder="Es. Nebulizzatore"></div>
              <div class="field"><label for="nuovo-pin">Pin GPIO (0–33)</label><input type="number" id="nuovo-pin" min="0" max="33" placeholder="Es. 14"></div>
            </div>
            <button class="btn-primary" onclick="aggiungiBottone()">Aggiungi Attuatore</button>
          </div>
        </div>

        <div class="panel" style="grid-column: 1 / -1;">
          <div class="panel-head">
            <h3 class="panel-title">Sensori Aggiuntivi Personalizzati</h3>
            <span class="chip" id="cnt-sns-extra" style="font-size:0.72rem;">0 / 6</span>
          </div>
          <p class="panel-desc">Configura sonde igrometriche analogiche calibrate (0–100%), ingressi ADC grezzi o contatti digitali. Il primo sensore calibrato (%) aggiorna anche l'umidita terreno.</p>
          <div id="sys-sns-list" class="item-list"></div>

          <div class="sub-box" style="margin-bottom:0;">
            <div class="sub-box-title">+ Nuova Card Sensore</div>
            <div class="form-row">
              <div class="field"><label for="sns-nome">Nome Sensore</label><input type="text" id="sns-nome" maxlength="28" placeholder="Es. Terreno Vaso 1"></div>
              <div class="field"><label for="sns-pin">Pin GPIO (0–39)</label><input type="number" id="sns-pin" min="0" max="39" placeholder="Es. 34"></div>
              <div class="field">
                <label for="sns-tipo">Tipo Lettura</label>
                <select id="sns-tipo" onchange="aggiornaVisibilitaCalibrazione()">
                  <option value="pct">Analogico Calibrato (%)</option>
                  <option value="raw">Analogico Grezzo (0-4095)</option>
                  <option value="dig">Digitale (ON/OFF)</option>
                </select>
              </div>
            </div>
            <div id="cal-box" class="form-row">
              <div class="field"><label for="sns-min">Valore ADC per 0% (es. secco)</label><input type="number" id="sns-min" min="0" max="4095" value="0"></div>
              <div class="field"><label for="sns-max">Valore ADC per 100% (es. bagnato)</label><input type="number" id="sns-max" min="0" max="4095" value="4095"></div>
            </div>
            <button class="btn-primary" onclick="aggiungiSensore()">Aggiungi Sensore</button>
          </div>
        </div>
      </div>
    </section>
  </div>

  <nav class="bottom-nav">
    <button class="m-tab active" data-tab="home" onclick="switchTab('home')">
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1"><rect x="3" y="3" width="7" height="9" rx="2"/><rect x="14" y="3" width="7" height="5" rx="2"/><rect x="14" y="12" width="7" height="9" rx="2"/><rect x="3" y="16" width="7" height="5" rx="2"/></svg>
      <span>Home</span>
    </button>
    <button class="m-tab" data-tab="auto" onclick="switchTab('auto')">
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1"><circle cx="12" cy="12" r="3"/><path d="M12 2v4"/><path d="M12 18v4"/><path d="m4.93 4.93 2.83 2.83"/><path d="m16.24 16.24 2.83 2.83"/><path d="M2 12h4"/><path d="M18 12h4"/></svg>
      <span>Automazioni</span>
    </button>
    <button class="m-tab" data-tab="sec" onclick="switchTab('sec')">
      <span class="nav-badge sec-badge">0</span>
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1"><path d="M12 22s8-4 8-10V5l-8-3-8 3v7c0 6 8 10 8 10z"/></svg>
      <span>Sicurezza</span>
    </button>
    <button class="m-tab" data-tab="sys" onclick="switchTab('sys')">
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M1.42 9a16 16 0 0 1 21.16 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><circle cx="12" cy="20" r="1"/></svg>
      <span>Sistema</span>
    </button>
  </nav>

  <div id="unlock-modal" class="modal-backdrop" onclick="if(event.target===this)chiudiModalSblocco()">
    <div class="modal-card">
      <h3 style="margin:0 0 8px;font-size:1.05rem;">Abilitazione Dispositivo</h3>
      <p style="margin:0 0 14px;font-size:0.82rem;color:var(--muted);">
        Inserisci la seconda password per sbloccare pompe, rele, automazioni e impostazioni su questo dispositivo.
      </p>
      <div class="field" style="margin-bottom:10px;">
        <label for="second-pass-input">Seconda Password / PIN</label>
        <input type="password" id="second-pass-input" autocomplete="off" placeholder="Inserisci la seconda password">
      </div>
      <div id="setup-second-pass-box" class="sub-box" style="display:none;margin-bottom:12px;">
        <div class="sub-box-title">Prima configurazione su questo dispositivo</div>
        <div class="field">
          <label for="new-second-pass-input">Imposta una nuova seconda password (min. 4 caratteri)</label>
          <input type="password" id="new-second-pass-input" autocomplete="off" placeholder="Scegli la seconda password">
        </div>
      </div>
      <div class="btn-group">
        <button id="btn-confirm-unlock" type="button" class="btn-primary" style="flex:2;" onclick="confermaSecondaPassword()">Sblocca Dispositivo</button>
        <button type="button" class="btn-sec" style="flex:1;" onclick="chiudiModalSblocco()">Annulla</button>
      </div>
    </div>
  </div>

  <div id="edit-modal" class="modal-backdrop" onclick="if(event.target===this)chiudiModal()">
    <div class="modal-card">
      <h3 id="modal-title" style="margin:0 0 14px;font-size:1.05rem;">Modifica</h3>
      <div id="modal-body"></div>
      <div class="btn-group" style="margin-top:14px;">
        <button class="btn-primary" style="flex:2;" onclick="confermaModal()">Salva Modifiche</button>
        <button class="btn-sec" style="flex:1;" onclick="chiudiModal()">Annulla</button>
      </div>
    </div>
  </div>
  <script>
    const SERRA_API_BASE = (window.location.protocol === 'file:' || !window.location.host)
      ? '__SERRA_BASE_URL__'
      : '';
    function apiUrl(path) {
      return SERRA_API_BASE ? (SERRA_API_BASE + path) : path;
    }

    let ultimoStato = null;
    let modalCtx = null;
    let toastTimer = null;
    const dirtyFields = new Set();

    const DEVICE_UNLOCK_KEY = 'serra_device_unlocked_v1';
    const DEVICE_PASS_HASH_KEY = 'serra_device_pass_hash_v1';
    let dispositivoAbilitato = false;

    function hashStringFallback(str) {
      let h1 = 0x811c9dc5;
      let h2 = 0x01000193;
      for (let i = 0; i < str.length; i++) {
        const ch = str.charCodeAt(i);
        h1 ^= ch;
        h1 = Math.imul(h1, 0x01000193);
        h2 ^= ch + i;
        h2 = Math.imul(h2, 0x85ebca6b);
      }
      return (h1 >>> 0).toString(16).padStart(8, '0') + (h2 >>> 0).toString(16).padStart(8, '0');
    }

    async function calcolaHashPassword(pwd) {
      if (window.crypto && window.crypto.subtle && window.isSecureContext) {
        const enc = new TextEncoder().encode(pwd);
        const buf = await window.crypto.subtle.digest('SHA-256', enc);
        return Array.from(new Uint8Array(buf)).map((b) => b.toString(16).padStart(2, '0')).join('');
      }
      return hashStringFallback(pwd);
    }

    function haSecondaPasswordImpostata() {
      try { return !!localStorage.getItem(DEVICE_PASS_HASH_KEY); } catch (e) { return false; }
    }

    function caricaStatoSbloccoDispositivo() {
      try { dispositivoAbilitato = haSecondaPasswordImpostata() && (localStorage.getItem(DEVICE_UNLOCK_KEY) === '1'); } catch (e) { dispositivoAbilitato = false; }
      applicaStatoBloccoDispositivo();
    }

    function applicaStatoBloccoDispositivo() {
      const banner = document.getElementById('device-lock-banner');
      const txt = document.getElementById('device-lock-text');
      const btnUnlock = document.getElementById('btn-unlock-device');
      const btnLock = document.getElementById('btn-lock-device');

      if (dispositivoAbilitato) {
        if (banner) { banner.classList.remove('warn'); banner.classList.add('ok'); }
        if (txt) txt.innerText = 'Dispositivo abilitato: comandi e configurazioni attivi.';
        if (btnUnlock) btnUnlock.style.display = 'none';
        if (btnLock) btnLock.style.display = 'inline-block';
      } else {
        if (banner) { banner.classList.remove('ok'); banner.classList.add('warn'); }
        if (txt) {
          txt.innerText = haSecondaPasswordImpostata()
            ? 'Sola visualizzazione: inserisci la seconda password per abilitare i comandi su questo dispositivo.'
            : 'Sola visualizzazione: imposta e inserisci la seconda password per abilitare questo dispositivo.';
        }
        if (btnUnlock) btnUnlock.style.display = 'inline-block';
        if (btnLock) btnLock.style.display = 'none';
      }

      const selectors = [
        '#tab-home .sw-card',
        '#tab-auto button, #tab-auto input, #tab-auto select',
        '#tab-sec button, #tab-sec input, #tab-sec select',
        '#tab-sys button, #tab-sys input, #tab-sys select'
      ];
      document.querySelectorAll(selectors.join(',')).forEach((el) => {
        if (!dispositivoAbilitato) {
          if (el.dataset.prevDisabled === undefined) el.dataset.prevDisabled = el.disabled ? '1' : '0';
          el.disabled = true;
          el.classList.add('locked');
        } else if (el.dataset.prevDisabled !== undefined) {
          el.disabled = (el.dataset.prevDisabled === '1');
          delete el.dataset.prevDisabled;
          if (!el.disabled) el.classList.remove('locked');
        }
      });

      if (ultimoStato && dispositivoAbilitato) aggiornaInterfaccia(ultimoStato);
    }

    function apriModalSblocco() {
      const hasPass = haSecondaPasswordImpostata();
      document.getElementById('second-pass-input').value = '';
      document.getElementById('new-second-pass-input').value = '';
      document.getElementById('setup-second-pass-box').style.display = hasPass ? 'none' : 'block';
      document.getElementById('btn-confirm-unlock').innerText = hasPass ? 'Sblocca Dispositivo' : 'Imposta e Sblocca';
      document.getElementById('unlock-modal').classList.add('open');
      setTimeout(() => document.getElementById('second-pass-input').focus(), 50);
    }

    function chiudiModalSblocco() { document.getElementById('unlock-modal').classList.remove('open'); }

    async function confermaSecondaPassword() {
      const hasPass = haSecondaPasswordImpostata();
      const inputPwd = document.getElementById('second-pass-input').value;

      if (!hasPass) {
        const newPwd = document.getElementById('new-second-pass-input').value;
        const scelta = newPwd || inputPwd;
        if (!scelta || scelta.length < 4) { showToast('Inserisci una seconda password di almeno 4 caratteri', true); return; }
        const h = await calcolaHashPassword(scelta);
        try { localStorage.setItem(DEVICE_PASS_HASH_KEY, h); localStorage.setItem(DEVICE_UNLOCK_KEY, '1'); } catch (e) {}
        dispositivoAbilitato = true; chiudiModalSblocco(); applicaStatoBloccoDispositivo();
        showToast('Seconda password impostata e dispositivo abilitato');
        return;
      }

      if (!inputPwd) { showToast('Inserisci la seconda password', true); return; }
      const salvatoHash = localStorage.getItem(DEVICE_PASS_HASH_KEY);
      const tentativoHash = await calcolaHashPassword(inputPwd);
      if (tentativoHash !== salvatoHash) { showToast('Seconda password errata', true); return; }
      try { localStorage.setItem(DEVICE_UNLOCK_KEY, '1'); } catch (e) {}
      dispositivoAbilitato = true; chiudiModalSblocco(); applicaStatoBloccoDispositivo();
      showToast('Dispositivo abilitato ai comandi');
    }

    function bloccaDispositivo() {
      dispositivoAbilitato = false;
      try { localStorage.setItem(DEVICE_UNLOCK_KEY, '0'); } catch (e) {}
      applicaStatoBloccoDispositivo();
      showToast('Dispositivo riportato in sola visualizzazione');
    }

    function richiedeSblocco() {
      if (!dispositivoAbilitato) {
        showToast('Dispositivo in sola visualizzazione', true);
        apriModalSblocco();
        return true;
      }
      return false;
    }

    document.querySelectorAll('.track-dirty').forEach((el) => {
      el.addEventListener('input', () => dirtyFields.add(el.id));
      el.addEventListener('focus', () => dirtyFields.add(el.id));
    });

    function clearDirty(ids) { ids.forEach((id) => dirtyFields.delete(id)); }
    function setValIfClean(id, val) {
      const el = document.getElementById(id);
      if (el && !dirtyFields.has(id) && document.activeElement !== el) el.value = val;
    }

    function escHtml(s) {
      return String(s ?? '').replace(/[&<>"']/g, (c) => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
    }

    function showToast(msg, isErr = false) {
      const t = document.getElementById('toast');
      t.innerText = msg;
      t.classList.toggle('err', isErr);
      t.classList.add('show');
      clearTimeout(toastTimer);
      toastTimer = setTimeout(() => t.classList.remove('show'), 2800);
    }

    function scaricaPaginaHtml() {
      const base = (ultimoStato && ultimoStato.wifiIp && ultimoStato.wifiIp !== 'Disconnesso')
        ? ('http://' + ultimoStato.wifiIp)
        : window.location.origin;
      let htmlDoc = '<!DOCTYPE html>\n' + document.documentElement.outerHTML;
      htmlDoc = htmlDoc.replace(/__SERRA_BASE_URL__/g, base);
      const blob = new Blob([htmlDoc], { type: 'text/html;charset=utf-8' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url; a.download = 'serra-smart.html';
      document.body.appendChild(a); a.click(); document.body.removeChild(a);
      setTimeout(() => URL.revokeObjectURL(url), 1000);
      showToast('File serra-smart.html scaricato');
    }

    const WEATHER_STORAGE_KEY = 'serra_meteo_giornaliero_v5';
    const WEATHER_CFG_KEY = 'serra_meteo_cfg_v5';
    const OGGI_STR = () => new Date().toISOString().slice(0, 10);
    const METEO_DEFAULT = { mode: 'manual', name: 'Copertino (73043)', lat: 40.2725, lon: 18.0574 };

    function caricaCfgMeteo() {
      try {
        const raw = localStorage.getItem(WEATHER_CFG_KEY);
        if (raw) {
          const p = JSON.parse(raw);
          if (typeof p.lat === 'number' && !isNaN(p.lat) && typeof p.lon === 'number' && !isNaN(p.lon)) {
            return { mode: 'manual', name: p.name || METEO_DEFAULT.name, lat: p.lat, lon: p.lon };
          }
        }
      } catch (e) {}
      return { ...METEO_DEFAULT };
    }

    function salvaCfgMeteo(cfg) {
      try { localStorage.setItem(WEATHER_CFG_KEY, JSON.stringify(cfg)); } catch (e) {}
      aggiornaBottoneModalitaMeteo(cfg);
    }

    function aggiornaBottoneModalitaMeteo(cfg) {
      const btn = document.getElementById('btn-w-mode');
      if (!btn) return;
      const isDefault = (Number(cfg.lat).toFixed(4) === Number(METEO_DEFAULT.lat).toFixed(4) && Number(cfg.lon).toFixed(4) === Number(METEO_DEFAULT.lon).toFixed(4));
      btn.className = isDefault ? 'chip ok' : 'chip warn';
      btn.innerText = isDefault ? 'Localita: Copertino (73043)' : 'Posizione: Manuale';
    }

    function apriBoxMeteoManuale() {
      const cfg = caricaCfgMeteo();
      const box = document.getElementById('w-manual-box');
      const mostra = box.style.display === 'none';
      box.style.display = mostra ? 'block' : 'none';
      if (mostra) {
        document.getElementById('w-manual-name').value = cfg.name || METEO_DEFAULT.name;
        document.getElementById('w-manual-lat').value = cfg.lat !== null ? cfg.lat : METEO_DEFAULT.lat;
        document.getElementById('w-manual-lon').value = cfg.lon !== null ? cfg.lon : METEO_DEFAULT.lon;
      }
    }

    async function cercaCittaMeteo() {
      const q = document.getElementById('w-city-input').value.trim();
      if (!q) { showToast('Scrivi il nome di una citta o CAP', true); return; }
      try {
        const res = await fetch(`https://geocoding-api.open-meteo.com/v1/search?name=${encodeURIComponent(q)}&count=1&language=it&format=json`);
        if (!res.ok) throw new Error('geo');
        const data = await res.json();
        const r = data && data.results && data.results[0];
        if (!r) { showToast('Localita non trovata', true); return; }
        const etichetta = [r.name, r.admin1, r.country_code].filter(Boolean).join(', ');
        document.getElementById('w-manual-name').value = etichetta;
        document.getElementById('w-manual-lat').value = Number(r.latitude).toFixed(4);
        document.getElementById('w-manual-lon').value = Number(r.longitude).toFixed(4);
        showToast(`Trovata: ${etichetta}`);
      } catch (e) { showToast('Errore durante la ricerca citta', true); }
    }

    async function salvaPosizioneMeteoManuale() {
      const lat = parseFloat(document.getElementById('w-manual-lat').value);
      const lon = parseFloat(document.getElementById('w-manual-lon').value);
      const name = document.getElementById('w-manual-name').value.trim() || 'Posizione manuale';
      if (isNaN(lat) || lat < -90 || lat > 90 || isNaN(lon) || lon < -180 || lon > 180) {
        showToast('Inserisci latitudine e longitudine valide', true); return;
      }
      salvaCfgMeteo({ mode: 'manual', name, lat, lon });
      try { localStorage.removeItem(WEATHER_STORAGE_KEY); } catch (e) {}
      document.getElementById('w-manual-box').style.display = 'none';
      await caricaMeteoPosizione(true);
    }

    async function usaPosizioneAutomatica() {
      salvaCfgMeteo({ ...METEO_DEFAULT });
      try { localStorage.removeItem(WEATHER_STORAGE_KEY); } catch (e) {}
      document.getElementById('w-manual-box').style.display = 'none';
      await caricaMeteoPosizione(true);
    }

    async function toggleModalitaMeteo() {
      const box = document.getElementById('w-manual-box');
      if (box.style.display === 'none') apriBoxMeteoManuale();
      else await usaPosizioneAutomatica();
    }

    function descriviCodiceMeteo(code) {
      const c = Number(code);
      if (c === 0) return { ico: '☀️', txt: 'Sereno' };
      if (c === 1) return { ico: '🌤️', txt: 'Preval. sereno' };
      if (c === 2) return { ico: '⛅', txt: 'Parz. nuvoloso' };
      if (c === 3) return { ico: '☁️', txt: 'Nuvoloso' };
      if (c === 45 || c === 48) return { ico: '🌫️', txt: 'Nebbia' };
      if ([51, 53, 55, 56, 57].includes(c)) return { ico: '🌦️', txt: 'Pioviggine' };
      if ([61, 63, 65, 66, 67].includes(c)) return { ico: '🌧️', txt: 'Pioggia' };
      if ([71, 73, 75, 77].includes(c)) return { ico: '❄️', txt: 'Neve' };
      if ([80, 81, 82].includes(c)) return { ico: '🌧️', txt: 'Rovesci' };
      if ([85, 86].includes(c)) return { ico: '🌨️', txt: 'Rovesci neve' };
      if ([95, 96, 99].includes(c)) return { ico: '⛈️', txt: 'Temporale' };
      return { ico: '🌡️', txt: 'Variabile' };
    }

    function nomeGiornoBreve(isoDate, idx) {
      if (idx === 0) return 'Oggi';
      if (idx === 1) return 'Domani';
      const d = new Date(isoDate + 'T12:00:00');
      if (isNaN(d.getTime())) return isoDate;
      return d.toLocaleDateString('it-IT', { weekday: 'short', day: '2-digit', month: '2-digit' });
    }

    function renderMeteo(payload) {
      if (!payload) return;
      const cur = payload.current || {};
      const daily = payload.daily || {};
      const codeNow = (cur.weather_code !== undefined) ? cur.weather_code : cur.codice_meteo;
      const tempNow = (cur.temperature_2m !== undefined) ? cur.temperature_2m : cur.temperatura_2m;
      const infoCur = descriviCodiceMeteo(codeNow);

      const icoEl = document.getElementById('w-now-ico');
      if (icoEl) icoEl.innerText = infoCur.ico;
      const tempEl = document.getElementById('w-now-temp');
      if (tempEl) tempEl.innerText = (tempNow !== undefined && tempNow !== null) ? Number(tempNow).toFixed(1) : '--';
      const coordsTxt = (payload.lat !== undefined && payload.lon !== undefined) ? ` (${Number(payload.lat).toFixed(2)}, ${Number(payload.lon).toFixed(2)})` : '';
      const locEl = document.getElementById('w-loc-info');
      if (locEl) locEl.innerText = `${payload.luogo || METEO_DEFAULT.name}${coordsTxt} · ${infoCur.txt}`;

      const times = Array.isArray(daily.time) ? daily.time : [];
      const codes = Array.isArray(daily.weather_code) ? daily.weather_code : [];
      const tmax = Array.isArray(daily.temperature_2m_max) ? daily.temperature_2m_max : [];
      const tmin = Array.isArray(daily.temperature_2m_min) ? daily.temperature_2m_min : [];
      const rain = Array.isArray(daily.precipitation_probability_max) ? daily.precipitation_probability_max : [];

      const grid = document.getElementById('w-days-grid');
      if (!grid) return;
      if (!times.length) { grid.innerHTML = '<div class="w-day"><span class="w-day-desc">Nessun dato giornaliero</span></div>'; return; }

      grid.innerHTML = times.slice(0, 7).map((iso, idx) => {
        const pulitoIso = String(iso || '').replace(/\s+/g, '');
        const st = descriviCodiceMeteo(codes[idx]);
        const maxV = (tmax[idx] !== undefined && tmax[idx] !== null) ? Math.round(tmax[idx]) + '°' : '--';
        const minV = (tmin[idx] !== undefined && tmin[idx] !== null) ? Math.round(tmin[idx]) + '°' : '--';
        const probPioggia = (rain[idx] !== undefined && rain[idx] !== null) ? `💧 ${rain[idx]}%` : '';
        return `
          <div class="w-day">
            <span class="w-day-name">${escHtml(nomeGiornoBreve(pulitoIso, idx))}</span>
            <span class="w-day-ico">${st.ico}</span>
            <span class="w-day-desc">${escHtml(st.txt)}</span>
            <span class="w-day-temp">Max ${maxV} · Min ${minV}</span>
            <span class="w-day-rain">${probPioggia}</span>
          </div>
        `;
      }).join('');
    }

    async function caricaMeteoPosizione(forza = false) {
      const cfg = caricaCfgMeteo();
      aggiornaBottoneModalitaMeteo(cfg);
      const oggi = OGGI_STR();

      if (!forza) {
        try {
          const cachedRaw = localStorage.getItem(WEATHER_STORAGE_KEY);
          if (cachedRaw) {
            const cached = JSON.parse(cachedRaw);
            if (cached && cached.giorno === oggi && cached.daily &&
                Number(cached.lat).toFixed(4) === Number(cfg.lat).toFixed(4) &&
                Number(cached.lon).toFixed(4) === Number(cfg.lon).toFixed(4)) {
              renderMeteo(cached);
              return;
            }
          }
        } catch (e) {}
      }

      try {
        const url = `https://api.open-meteo.com/v1/forecast?latitude=${encodeURIComponent(cfg.lat)}&longitude=${encodeURIComponent(cfg.lon)}&current=temperature_2m,weather_code&daily=weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max&timezone=auto&forecast_days=7`;
        const wRes = await fetch(url, { cache: 'no-store' });
        if (!wRes.ok) throw new Error('HTTP ' + wRes.status);
        const wJson = await wRes.json();

        const payload = {
          giorno: oggi,
          aggiornatoIl: new Date().toLocaleDateString('it-IT', { day: '2-digit', month: '2-digit' }),
          lat: cfg.lat, lon: cfg.lon, luogo: cfg.name,
          current: wJson.current || {}, daily: wJson.daily || {}
        };
        try { localStorage.setItem(WEATHER_STORAGE_KEY, JSON.stringify(payload)); } catch (e) {}
        renderMeteo(payload);
        if (forza) showToast('Previsioni meteo aggiornate');
      } catch (e) {
        const locEl = document.getElementById('w-loc-info');
        if (locEl) locEl.innerText = `${cfg.name} · Errore (${e.message || 'rete'})`;
        if (forza) showToast('Impossibile aggiornare il meteo', true);
      }
    }

    function applicaTema(theme) {
      document.documentElement.setAttribute('data-theme', theme);
      const meta = document.querySelector('meta[name="theme-color"]');
      if (meta) meta.setAttribute('content', theme === 'light' ? '#f1f5f9' : '#0b1215');
      document.getElementById('theme-ico').innerHTML = theme === 'light'
        ? '<path d="M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9Z"/>'
        : '<circle cx="12" cy="12" r="4"/><path d="M12 2v2"/><path d="M12 20v2"/><path d="m4.93 4.93 1.41 1.41"/><path d="m17.66 17.66 1.41 1.41"/><path d="M2 12h2"/><path d="M20 12h2"/><path d="m6.34 17.66-1.41 1.41"/><path d="m19.07 4.93-1.41 1.41"/>';
    }

    function toggleTheme() {
      const cur = document.documentElement.getAttribute('data-theme') || 'dark';
      const next = cur === 'dark' ? 'light' : 'dark';
      try { localStorage.setItem('serra_theme', next); } catch (e) {}
      applicaTema(next);
    }

    try {
      const savedTheme = localStorage.getItem('serra_theme');
      if (savedTheme === 'light' || savedTheme === 'dark') applicaTema(savedTheme);
    } catch (e) {}

    function switchTab(tabId) {
      document.querySelectorAll('.tab-pane').forEach((p) => p.classList.toggle('active', p.id === 'tab-' + tabId));
      document.querySelectorAll('.d-tab, .m-tab').forEach((b) => b.classList.toggle('active', b.dataset.tab === tabId));
      window.scrollTo({ top: 0, behavior: 'smooth' });
    }

    function togglePass() {
      const el = document.getElementById('wifi-pass');
      el.type = el.type === 'password' ? 'text' : 'password';
    }

    function aggiornaVisibilitaCalibrazione() {
      document.getElementById('cal-box').style.display = document.getElementById('sns-tipo').value === 'pct' ? 'grid' : 'none';
    }

    const fmtCm = (v) => { const n = Number(v) || 0; return Number.isInteger(n) ? String(n) : n.toFixed(1); };
    const pad2 = (n) => String(Number(n) || 0).padStart(2, '0');
    const formattaResidua = (sec) => {
      const s = Math.max(0, Number(sec) || 0);
      const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), rSec = s % 60;
      if (h > 0) return `${h}h ${m}m`;
      if (m > 0) return `${m}m ${rSec}s`;
      return `${rSec}s`;
    };

    function setDiag(id, hasErr, errTxt = 'ANOMALIA') {
      const el = document.getElementById(id);
      el.classList.toggle('err', !!hasErr);
      el.innerText = hasErr ? errTxt : 'OK';
    }

    function aggiornaSwitchCard(id, subId, attivo, bloccato, motivoBlocco = 'Bloccato', testoOn = 'Attivo', testoOff = 'Spento') {
      const btn = document.getElementById('btn-' + id);
      const sub = document.getElementById(subId);
      btn.classList.remove('on', 'locked');
      if (bloccato) {
        btn.classList.add('locked'); btn.disabled = true; sub.innerText = motivoBlocco;
      } else {
        btn.disabled = !dispositivoAbilitato;
        if (!dispositivoAbilitato) btn.classList.add('locked');
        btn.classList.toggle('on', !!attivo);
        sub.innerText = !dispositivoAbilitato ? 'Sola lettura (blocca/sblocca)' : (attivo ? testoOn : testoOff);
      }
    }

    function renderExtraLists(sensori, bottoni, bloccoGen) {
      const homeSnsWrap = document.getElementById('home-extra-sns-wrap');
      const homeSnsGrid = document.getElementById('home-extra-sns');
      homeSnsWrap.style.display = sensori.length ? 'block' : 'none';
      homeSnsGrid.innerHTML = sensori.map((s) => `
        <div class="b-card ${s.guasto ? 'warn' : ''}">
          <div class="b-top">
            <span class="b-label">${escHtml(s.nome)}</span>
            <button class="m-btn" style="width:26px;height:26px;" onclick="apriModalSensore(${s.idx})" title="Modifica">&#9998;</button>
          </div>
          <div>
            <div class="b-val" style="font-size:1.45rem;">${escHtml(s.valore)}</div>
            <div class="b-sub" style="margin-top:6px;">GPIO ${s.pin}${s.guasto ? ' · Lettura anomala' : ''}</div>
          </div>
        </div>
      `).join('');

      document.getElementById('cnt-sns-extra').innerText = `${sensori.length} / 6`;
      document.getElementById('sys-sns-list').innerHTML = sensori.length ? sensori.map((s, pos) => `
        <div class="list-row">
          <div>
            <strong>${escHtml(s.nome)}</strong> · <span style="color:var(--cyan);font-weight:700;">${escHtml(s.valore)}</span>
            <div class="list-meta">GPIO ${s.pin} · Tipo: ${escHtml(s.tipo.toUpperCase())}${s.tipo === 'pct' ? ` (${s.minRaw}–${s.maxRaw})` : ''}</div>
          </div>
          <div class="mini-btns">
            ${pos > 0 ? `<button class="m-btn" onclick="spostaSensore(${s.idx},-1)">&#8593;</button>` : ''}
            ${pos < sensori.length - 1 ? `<button class="m-btn" onclick="spostaSensore(${s.idx},1)">&#8595;</button>` : ''}
            <button class="m-btn" onclick="apriModalSensore(${s.idx})">&#9998;</button>
            <button class="m-btn del" onclick="eliminaSensore(${s.idx})">&#10005;</button>
          </div>
        </div>
      `).join('') : '<div class="list-meta">Nessun sensore aggiuntivo configurato.</div>';

      const homeBtns = document.getElementById('home-extra-btns');
      homeBtns.innerHTML = bottoni.map((b) => {
        const locked = bloccoGen || !!b.guasto || !dispositivoAbilitato;
        return `
          <button class="sw-card ${locked ? 'locked' : (b.stato ? 'on' : '')}" ${locked ? 'disabled' : ''} onclick="toggleExtra(${b.idx})">
            <div class="sw-left">
              <div class="sw-ico"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"><path d="M18.36 6.64a9 9 0 1 1-12.73 0"/><line x1="12" y1="2" x2="12" y2="12"/></svg></div>
              <div style="min-width:0;">
                <span class="sw-title">${escHtml(b.nome)}</span>
                <span class="sw-sub">${b.guasto ? 'Guasto GPIO ' + b.pin : (!dispositivoAbilitato ? 'Sola lettura' : (locked ? 'Bloccato' : (b.stato ? 'Attivo · GPIO ' + b.pin : 'Spento · GPIO ' + b.pin)))}</span>
              </div>
            </div>
            <div class="switch-pill"></div>
          </button>
        `;
      }).join('');

      document.getElementById('cnt-btn-extra').innerText = `${bottoni.length} / 8`;
      document.getElementById('sys-btn-list').innerHTML = bottoni.length ? bottoni.map((b, pos) => `
        <div class="list-row">
          <div>
            <strong>${escHtml(b.nome)}</strong>
            <div class="list-meta">GPIO ${b.pin} · Stato: ${b.stato ? 'ON' : 'OFF'}</div>
          </div>
          <div class="mini-btns">
            ${pos > 0 ? `<button class="m-btn" onclick="spostaBottone(${b.idx},-1)">&#8593;</button>` : ''}
            ${pos < bottoni.length - 1 ? `<button class="m-btn" onclick="spostaBottone(${b.idx},1)">&#8595;</button>` : ''}
            <button class="m-btn" onclick="apriModalBottone(${b.idx})">&#9998;</button>
            <button class="m-btn del" onclick="eliminaBottone(${b.idx})">&#10005;</button>
          </div>
        </div>
      `).join('') : '<div class="list-meta">Nessun attuatore aggiuntivo configurato.</div>';
    }

    function aggiornaInterfaccia(data) {
      ultimoStato = data;

      document.getElementById('conn-dot').classList.remove('offline');
      document.getElementById('conn-text').innerText = data.apAttivo ? 'Modalita AP' : 'ESP32 Online';
      document.getElementById('clock-pill').innerText = data.dataOra || 'Sync NTP...';

      const c1Alt = Number(data.c1Alt ?? 50), c1Min = Number(data.c1Min ?? 10), c1Alta = Number(data.c1Alta ?? 45), c1Max = Number(data.c1Max ?? 48);
      const c2Alt = Number(data.c2Alt ?? 50), c2Min = Number(data.c2Min ?? 10), c2Avvio = Number(data.c2Avvio ?? 20), c2Max = Number(data.c2Max ?? 48);

      const temp = Number(data.temp) || 0, hum = Number(data.hum) || 0, soil = Number(data.soil) || 0, surr = !!data.surriscaldamento;

      document.getElementById('val-temp').innerText = temp.toFixed(1);
      document.getElementById('bar-temp').style.width = Math.max(0, Math.min(100, (temp / 50) * 100)) + '%';
      document.getElementById('bar-temp').style.background = surr ? 'var(--red)' : 'var(--amber)';
      document.getElementById('sub-temp').innerText = `Ventola: ${Number(data.sogliaTemp).toFixed(1)}°C · Max: ${Number(data.sogliaSurriscaldamento).toFixed(0)}°C`;
      document.getElementById('card-temp').classList.toggle('danger', surr);

      document.getElementById('val-hum').innerText = hum.toFixed(0);
      document.getElementById('bar-hum').style.width = Math.max(0, Math.min(100, hum)) + '%';
      document.getElementById('sub-hum').innerText = `Soglia ventola: ${Number(data.sogliaHum).toFixed(0)}%`;

      document.getElementById('val-soil').innerText = soil;
      document.getElementById('bar-soil').style.width = Math.max(0, Math.min(100, soil)) + '%';
      document.getElementById('sub-soil').innerText = data.soilAuto
        ? (data.soilInIrrigazione
            ? `Pompa ON (${formattaResidua(data.soilPompaResiduaSec)})`
            : (data.soilInPausa
                ? `Pausa: ${formattaResidua(data.soilPausaResiduaSec)}`
                : `Check ${Number(data.soilIntervalloMin || 50).toFixed(0)}m · Target ${Number(data.soilTarget).toFixed(0)}%`))
        : `Auto OFF · Target ${Number(data.soilTarget).toFixed(0)}%`;

      const batPct = Math.max(0, Math.min(100, Number(data.batPct) || 0));
      const batV = Number(data.batVolt || 0).toFixed(2);
      const batOn = !!data.batAusiliaria, cutoff = !!data.cutoffBatteria;
      document.getElementById('val-bat').innerText = batPct;
      const barBat = document.getElementById('bar-bat');
      barBat.style.width = batPct + '%';
      barBat.style.background = (cutoff || batPct <= 20) ? 'var(--red)' : (batPct <= 35 ? 'var(--amber)' : 'var(--emerald)');
      document.getElementById('sub-bat').innerText = `${batV} V · ${cutoff ? 'CUT-OFF' : (batOn ? 'IN USO' : 'Standby')}`;
      document.getElementById('card-bat').classList.toggle('danger', cutoff || !!data.allarmeBatBassa || !!data.anomaliaBat);

      const acq1 = Number(data.acqua) || 0;
      const pct1 = c1Alt > 0 ? Math.max(0, Math.min(100, Math.round((acq1 / c1Alt) * 100))) : 0;
      document.getElementById('val-c1').innerText = acq1.toFixed(1);
      document.getElementById('pct-c1').innerText = pct1 + '%';
      const fill1 = document.getElementById('tank-fill-c1');
      fill1.style.height = pct1 + '%';
      fill1.classList.toggle('low', !!data.allarmeAcqua);
      document.getElementById('tank-min-c1').style.bottom = (c1Alt > 0 ? Math.min(100, (c1Min / c1Alt) * 100) : 20) + '%';
      document.getElementById('tank-max-c1').style.bottom = (c1Alt > 0 ? Math.min(100, (c1Max / c1Alt) * 100) : 95) + '%';
      document.getElementById('card-c1').classList.toggle('danger', !!data.allarmeAcqua);
      const b1 = document.getElementById('badge-c1');
      b1.className = 'chip ' + (data.allarmeAcqua ? 'crit' : (data.allarmeMaxC1 ? 'warn' : 'ok'));
      b1.style.cssText = 'padding:4px 9px;font-size:0.7rem;';
      b1.innerText = data.allarmeAcqua ? 'AL MINIMO' : (data.allarmeMaxC1 ? 'OLTRE MAX' : 'OK');
      document.getElementById('meta-c1').innerHTML = `<span>Cap: ${fmtCm(c1Alt)} cm</span><span>Min: ${fmtCm(c1Min)} cm</span><span>P1: &gt;${fmtCm(c1Alta)} cm</span><span>Max: ${fmtCm(c1Max)} cm</span>`;

      const acq2 = Number(data.acqua2) || 0;
      const pct2 = c2Alt > 0 ? Math.max(0, Math.min(100, Math.round((acq2 / c2Alt) * 100))) : 0;
      document.getElementById('val-c2').innerText = acq2.toFixed(1);
      document.getElementById('pct-c2').innerText = pct2 + '%';
      const fill2 = document.getElementById('tank-fill-c2');
      fill2.style.height = pct2 + '%';
      fill2.classList.toggle('low', !!data.allarmeAcqua2 || !!data.allarmeMaxC2);
      document.getElementById('tank-min-c2').style.bottom = (c2Alt > 0 ? Math.min(100, (c2Min / c2Alt) * 100) : 20) + '%';
      document.getElementById('tank-max-c2').style.bottom = (c2Alt > 0 ? Math.min(100, (c2Max / c2Alt) * 100) : 95) + '%';
      document.getElementById('card-c2').classList.toggle('danger', !!data.allarmeAcqua2 || !!data.allarmeMaxC2);
      const b2 = document.getElementById('badge-c2');
      b2.className = 'chip ' + ((data.allarmeMaxC2 || data.allarmeAcqua2) ? 'crit' : 'ok');
      b2.style.cssText = 'padding:4px 9px;font-size:0.7rem;';
      b2.innerText = data.allarmeMaxC2 ? 'PIENA!' : (data.allarmeAcqua2 ? 'SOTTO MIN' : (data.travaso ? 'TRAVASO' : 'OK'));
      document.getElementById('meta-c2').innerHTML = `<span>Cap: ${fmtCm(c2Alt)} cm</span><span>Min: ${fmtCm(c2Min)} cm</span><span>Avvio: ${fmtCm(c2Avvio)} cm</span><span>Max: ${fmtCm(c2Max)} cm</span>`;

      const emergStop = !!data.emergStop, bypass = !!data.emergBypass;
      const bloccoGen = emergStop || cutoff || (!!data.bloccoCiclo && !bypass);
      const motivoGen = emergStop ? 'Arresto emergenza' : (cutoff ? 'Cut-off batteria' : 'Blocco commutazioni');
      const bloccoP1 = bloccoGen || ((data.allarmeMaxC2 || data.allarmeAcqua) && !bypass);
      const motivoP1 = bloccoGen ? motivoGen : (data.allarmeMaxC2 ? `Bloccata: Cisterna 2 PIENA (≥${fmtCm(c2Max)}cm)` : `Stop: C1 al minimo (≤${fmtCm(c1Min)}cm)`);

      document.getElementById('lbl-pompa').innerText = `Pompa 1 · C1 → C2 (>${fmtCm(c1Alta)}cm)`;
      aggiornaSwitchCard('pompa', 'sub-pompa', data.pompa, bloccoP1, motivoP1, 'Svuotamento C1 → C2', 'Spenta');
      aggiornaSwitchCard('pompa2', 'sub-pompa2', data.pompa2, bloccoGen || (data.allarmeAcqua && !bypass), bloccoGen ? motivoGen : `Bloccata: C1 < ${fmtCm(c1Min)}cm`, 'In funzione', 'Spenta');
      aggiornaSwitchCard('travaso', 'sub-travaso', data.travaso, bloccoGen || (data.allarmeAcqua2 && !bypass), bloccoGen ? motivoGen : `Bloccato: C2 < ${fmtCm(c2Min)}cm`, 'Travaso in corso', 'Spenta');
      aggiornaSwitchCard('autotravaso', 'sub-autotravaso', data.autoTravaso, emergStop || cutoff, motivoGen, 'Automatico attivo', 'Disattivato');
      aggiornaSwitchCard('luce', 'sub-luce', data.luce, bloccoGen || (surr && !bypass), bloccoGen ? motivoGen : 'Bloccata per calore', 'Accesa', 'Spenta');
      aggiornaSwitchCard('ventola', 'sub-ventola', data.ventola, emergStop || cutoff || (!!data.bloccoCiclo && !bypass && !surr), motivoGen, 'Ricircolo attivo', 'Spenta');
      document.getElementById('ico-ventola').classList.toggle('spin-on', !!data.ventola);

      const alerts = [];
      if (data.allarmeMaxC2) alerts.push({ lv: 'crit', txt: `CISTERNA 2 PIENA (${acq2.toFixed(1)} / ${fmtCm(c2Max)} cm): Pompa 1 bloccata!`, tab: 'home', btn: '' });
      if (data.apAttivo) alerts.push({ lv: 'info', txt: 'Modalita AP Setup attiva (192.168.4.1). Configura il Wi-Fi di casa.', tab: 'sys', btn: 'Wi-Fi' });
      if (emergStop) alerts.push({ lv: 'crit', txt: 'ARRESTO DI EMERGENZA ATTIVO: tutte le uscite sono bloccate.', tab: 'sec', btn: 'Sblocca' });
      if (cutoff) alerts.push({ lv: 'crit', txt: `CUT-OFF BATTERIA: tensione (${batV}V) sotto soglia minima!`, tab: 'sec', btn: 'Verifica' });
      if (surr) alerts.push({ lv: 'crit', txt: `SURRISCALDAMENTO SERRA (${temp.toFixed(1)}°C): ventola forzata e luci spente.`, tab: 'sec', btn: 'Sicurezza' });

      const haGuastiHw = !!(data.anomaliaClima || data.anomaliaUs1 || data.anomaliaUs2 || data.anomaliaBat || data.bloccoCiclo || (data.sensoriExtra||[]).some(s=>s.guasto) || (data.bottoniExtra||[]).some(b=>b.guasto));
      if (haGuastiHw) alerts.push({ lv: 'crit', txt: 'Anomalia sensori o blocco commutazioni rilevato.', tab: 'sec', btn: 'Diagnostica' });
      if (!cutoff && data.allarmeBatBassa) alerts.push({ lv: 'warn', txt: `Batteria ausiliaria scarica (${batPct}%). Verificare ricarica.`, tab: 'sec', btn: 'Batteria' });
      if (!emergStop && data.notteAttiva) alerts.push({ lv: 'warn', txt: `Sospensione notturna attiva (${pad2(data.notteInizio)}:00 – ${pad2(data.notteFine)}:00).`, tab: 'auto', btn: 'Orari' });
      if (data.allarmeAcqua) alerts.push({ lv: 'warn', txt: `Cisterna 1 al livello minimo (${fmtCm(c1Min)} cm): Pompa 1 fermata.`, tab: 'home', btn: '' });
      if (data.allarmeAcqua2) alerts.push({ lv: 'info', txt: `Cisterna 2 sotto livello minimo (${fmtCm(c2Min)} cm).`, tab: 'home', btn: '' });
      if (data.allarmeMaxC1) alerts.push({ lv: 'warn', txt: `Cisterna 1 oltre livello massimo (${fmtCm(c1Max)} cm).`, tab: 'home', btn: '' });

      const aWrap = document.getElementById('alerts-wrap');
      aWrap.classList.toggle('show', alerts.length > 0);
      aWrap.innerHTML = alerts.map((a) => `
        <div class="alert-item ${a.lv}">
          <div class="alert-left"><span>&#9888;</span><span>${escHtml(a.txt)}</span></div>
          ${a.btn ? `<button class="alert-btn" onclick="switchTab('${a.tab}')">${a.btn}</button>` : ''}
        </div>
      `).join('');

      let secCount = 0;
      if (emergStop) secCount++; if (cutoff) secCount++; if (surr) secCount++;
      if (data.anomaliaClima) secCount++; if (data.anomaliaUs1) secCount++; if (data.anomaliaUs2) secCount++;
      if (data.anomaliaBat) secCount++; if (data.bloccoCiclo) secCount++;
      document.querySelectorAll('.sec-badge').forEach((b) => { b.innerText = secCount; b.classList.toggle('show', secCount > 0); });

      const mp = document.getElementById('mode-pill');
      mp.className = 'chip';
      if (!dispositivoAbilitato) { mp.classList.add('warn'); mp.innerText = 'Sola Lettura'; }
      else if (emergStop || cutoff || surr || haGuastiHw || data.allarmeMaxC2) {
        mp.classList.add('crit');
        mp.innerText = emergStop ? 'E-STOP ATTIVO' : (cutoff ? 'Cut-Off Bat' : (surr ? 'Allarme Calore' : (data.allarmeMaxC2 ? 'Cisterna 2 Piena' : 'Anomalia HW')));
      } else if (data.apAttivo || batOn || data.notteAttiva || data.emergManuale) {
        mp.classList.add('warn');
        mp.innerText = data.apAttivo ? 'Setup Wi-Fi' : (batOn ? `Batteria ${batPct}%` : (data.notteAttiva ? 'Modo Notte' : 'Manuale'));
      } else { mp.classList.add('ok'); mp.innerText = 'Automatica'; }

      setValIfClean('soglia-temp', Number(data.sogliaTemp).toFixed(1));
      setValIfClean('soglia-hum', Number(data.sogliaHum).toFixed(0));
      setValIfClean('soil-intervallo-min', Number(data.soilIntervalloMin ?? 50).toFixed(0));
      setValIfClean('soil-durata-min', Number(data.soilDurataMin ?? 2).toFixed(1));
      setValIfClean('soil-target', Number(data.soilTarget).toFixed(0));
      setValIfClean('soil-pausa-ore', Number(data.soilPausaOre).toFixed(1));
      setValIfClean('notte-inizio', Number(data.notteInizio));
      setValIfClean('notte-fine', Number(data.notteFine));
      setValIfClean('soglia-surriscaldamento', Number(data.sogliaSurriscaldamento || 40).toFixed(1));
      setValIfClean('tensione-cutoff', Number(data.tensioneCutoff || 3.25).toFixed(2));
      setValIfClean('c1-alt', c1Alt.toFixed(1)); setValIfClean('c1-min', c1Min.toFixed(1)); setValIfClean('c1-alta', c1Alta.toFixed(1)); setValIfClean('c1-max', c1Max.toFixed(1));
      setValIfClean('c2-alt', c2Alt.toFixed(1)); setValIfClean('c2-min', c2Min.toFixed(1)); setValIfClean('c2-avvio', c2Avvio.toFixed(1)); setValIfClean('c2-max', c2Max.toFixed(1));
      if (data.wifiSsid) setValIfClean('wifi-ssid', data.wifiSsid);

      const intMin = Number(data.soilIntervalloMin ?? 50).toFixed(0);
      const durMin = Number(data.soilDurataMin ?? 2).toFixed(1);
      const tgtPct = Number(data.soilTarget ?? 60).toFixed(0);
      const pauOre = Number(data.soilPausaOre ?? 4).toFixed(1);

      document.getElementById('btn-soil-auto').classList.toggle('on', !!data.soilAuto);
      document.getElementById('lbl-soil-auto').innerText = data.soilAuto ? 'ON' : 'OFF';
      if (data.soilAuto && data.soilInIrrigazione) {
        document.getElementById('soil-pause-info').innerText = `Pompa attiva (${durMin} min): spegnimento tra ${formattaResidua(data.soilPompaResiduaSec)}, poi rilettura e pausa ${pauOre}h.`;
      } else if (data.soilAuto && data.soilInPausa) {
        document.getElementById('soil-pause-info').innerText = `In pausa (${pauOre}h). Rilettura e controllo tra ${formattaResidua(data.soilPausaResiduaSec)}.`;
      } else if (data.soilAuto) {
        document.getElementById('soil-pause-info').innerText = `Controllo ogni ${intMin} min (prossimo tra ${formattaResidua(data.soilCheckResiduaSec)}): se < ${tgtPct}%, pompa per ${durMin} min poi rilettura e pausa ${pauOre}h.`;
      } else {
        document.getElementById('soil-pause-info').innerText = `Controllo ogni ${intMin} min: se < ${tgtPct}%, avvia pompa per ${durMin} min, rifa la lettura e attende ${pauOre}h.`;
      }

      document.getElementById('btn-notte-auto').classList.toggle('on', !!data.notteAuto);
      document.getElementById('lbl-notte-auto').innerText = data.notteAuto ? 'ON' : 'OFF';
      document.getElementById('notte-info').innerText = data.notteAuto
        ? (data.notteAttiva ? `Sospensione notturna IN CORSO (${pad2(data.notteInizio)}:00 – ${pad2(data.notteFine)}:00).` : `Programmata dalle ${pad2(data.notteInizio)}:00 alle ${pad2(data.notteFine)}:00.`)
        : `Disattivata (operativita continua 24h). Fascia salvata: ${pad2(data.notteInizio)}:00 – ${pad2(data.notteFine)}:00.`;

      const estopBtn = document.getElementById('btn-emerg-stop');
      estopBtn.classList.toggle('active', emergStop);
      estopBtn.innerText = emergStop ? 'DISATTIVA ARRESTO EMERGENZA' : 'BLOCCA TUTTE LE USCITE';

      setDiag('dg-clima', data.anomaliaClima, 'ASSENTE');
      setDiag('dg-us1', data.anomaliaUs1, 'FUORI PORTATA');
      setDiag('dg-us2', data.anomaliaUs2, 'FUORI PORTATA');
      setDiag('dg-bat', data.anomaliaBat, 'TENSIONE ERR');
      setDiag('dg-ciclo', data.bloccoCiclo, 'BLOCCATO');
      setDiag('dg-cutoff', cutoff, 'ATTIVO');

      const emMode = document.getElementById('btn-emerg-mode');
      emMode.className = 'chip ' + (data.emergManuale ? 'warn' : 'ok');
      emMode.innerText = data.emergManuale ? 'Modalita: Manuale' : 'Modalita: Autonoma';

      document.getElementById('btn-emerg-bat').classList.toggle('blue-on', batOn);
      document.getElementById('st-em-bat').innerText = batOn ? `ON (${batPct}%)` : `OFF (${batPct}%)`;
      document.getElementById('btn-auto-bat').classList.toggle('blue-on', !!data.autoBatGuasto);
      document.getElementById('st-auto-bat').innerText = data.autoBatGuasto ? 'ON' : 'OFF';
      document.getElementById('btn-emerg-bypass').classList.toggle('active', bypass);
      document.getElementById('st-em-byp').innerText = bypass ? 'ATTIVO' : 'OFF';
      document.getElementById('btn-emerg-calore').classList.toggle('active', surr || !!data.ventola);
      document.getElementById('st-em-vent').innerText = data.ventola ? 'ACCESA' : 'SPENTA';

      const wb = document.getElementById('wifi-badge');
      wb.className = 'chip ' + (data.apAttivo ? 'warn' : 'ok');
      wb.innerText = data.apAttivo ? 'AP Captive' : 'Connesso';
      document.getElementById('wifi-current-info').innerText = data.apAttivo
        ? `Rete AP: Serra-Setup (192.168.4.1) · Rete target: ${data.wifiSsid || '--'}`
        : `Connesso a: ${data.wifiSsid || '--'} · Indirizzo IP: ${data.wifiIp || '--'}`;

      renderExtraLists(data.sensoriExtra || [], data.bottoniExtra || [], bloccoGen);
      if (!dispositivoAbilitato) applicaStatoBloccoDispositivo();
    }

    async function api(url) {
      const ctrl = (typeof AbortController !== 'undefined') ? new AbortController() : null;
      const timer = ctrl ? setTimeout(() => ctrl.abort(), 5000) : null;
      try {
        const res = await fetch(apiUrl(url), { cache: 'no-store', signal: ctrl ? ctrl.signal : undefined });
        if (timer) clearTimeout(timer);
        if (!res.ok) throw new Error('HTTP ' + res.status);
        return await res.json();
      } catch (e) {
        if (timer) clearTimeout(timer);
        document.getElementById('conn-dot').classList.add('offline');
        document.getElementById('conn-text').innerText = 'Riconnessione...';
        return null;
      }
    }

    async function caricaDati() { const d = await api('/api/dati'); if (d) aggiornaInterfaccia(d); }
    async function toggle(dev) { if (richiedeSblocco()) return; const d = await api('/api/toggle?dev=' + encodeURIComponent(dev)); if (d) aggiornaInterfaccia(d); }
    async function toggleExtra(idx) {
      if (richiedeSblocco()) return;
      if (ultimoStato && (ultimoStato.emergStop || ultimoStato.cutoffBatteria)) return;
      const d = await api('/api/toggle-extra?idx=' + idx);
      if (d) aggiornaInterfaccia(d);
    }

    async function salvaWifi() {
      if (richiedeSblocco()) return;
      const ssid = document.getElementById('wifi-ssid').value.trim();
      const pass = document.getElementById('wifi-pass').value;
      if (!ssid) { showToast('Inserisci il nome della rete Wi-Fi', true); return; }
      clearDirty(['wifi-ssid', 'wifi-pass']);
      showToast('Connessione Wi-Fi in corso...');
      const d = await api(`/api/wifi-cfg?ssid=${encodeURIComponent(ssid)}&pass=${encodeURIComponent(pass)}`);
      if (d) aggiornaInterfaccia(d);
    }

    async function salvaCisterneCfg() {
      if (richiedeSblocco()) return;
      const c1Alt = parseFloat(document.getElementById('c1-alt').value), c1Min = parseFloat(document.getElementById('c1-min').value), c1Alta = parseFloat(document.getElementById('c1-alta').value), c1Max = parseFloat(document.getElementById('c1-max').value);
      const c2Alt = parseFloat(document.getElementById('c2-alt').value), c2Min = parseFloat(document.getElementById('c2-min').value), c2Avvio = parseFloat(document.getElementById('c2-avvio').value), c2Max = parseFloat(document.getElementById('c2-max').value);

      if ([c1Alt, c1Min, c1Alta, c1Max, c2Alt, c2Min, c2Avvio, c2Max].some(isNaN)) { showToast('Compila tutti i valori in cm', true); return; }
      if (c1Alt < 5 || c1Alt > 400 || c1Min < 0 || c1Min >= c1Alt || c1Alta <= c1Min || c1Alta > c1Alt || c1Max <= c1Min || c1Max > c1Alt) { showToast('Cisterna 1: verifica Min < Alta/Max <= Altezza', true); return; }
      if (c2Alt < 5 || c2Alt > 400 || c2Min < 0 || c2Min >= c2Alt || c2Avvio <= c2Min || c2Avvio > c2Alt || c2Max <= c2Min || c2Max > c2Alt) { showToast('Cisterna 2: verifica Min < Avvio/Max <= Altezza', true); return; }

      clearDirty(['c1-alt', 'c1-min', 'c1-alta', 'c1-max', 'c2-alt', 'c2-min', 'c2-avvio', 'c2-max']);
      const qs = `c1Alt=${c1Alt}&c1Min=${c1Min}&c1Alta=${c1Alta}&c1Max=${c1Max}&c2Alt=${c2Alt}&c2Min=${c2Min}&c2Avvio=${c2Avvio}&c2Max=${c2Max}`;
      const d = await api('/api/cisterne-cfg?' + qs);
      if (d) { aggiornaInterfaccia(d); showToast('Parametri cisterne salvati'); }
    }

    async function resetCisterneCfg() {
      if (richiedeSblocco()) return;
      clearDirty(['c1-alt', 'c1-min', 'c1-alta', 'c1-max', 'c2-alt', 'c2-min', 'c2-avvio', 'c2-max']);
      const d = await api('/api/cisterne-cfg?reset=1');
      if (d) { aggiornaInterfaccia(d); showToast('Ripristinati valori cisterne predefiniti'); }
    }

    async function toggleEmergMode() {
      if (richiedeSblocco()) return;
      const d = await api('/api/emerg-cfg?mode=toggle');
      if (d) { aggiornaInterfaccia(d); showToast(d.emergManuale ? 'Modalita manuale attiva' : 'Modalita autonoma attiva'); }
    }

    async function comandoEmergenza(cmd) {
      if (richiedeSblocco()) return;
      const d = await api('/api/emerg-cfg?cmd=' + encodeURIComponent(cmd));
      if (d) {
        aggiornaInterfaccia(d);
        if (cmd === 'reset-guasti') showToast('Blocchi e anomalie resettati');
        else if (cmd === 'stop') showToast(d.emergStop ? 'ARRESTO EMERGENZA ATTIVATO' : 'Uscite sbloccate', d.emergStop);
      }
    }

    async function salvaEmergSoglie() {
      if (richiedeSblocco()) return;
      const s = parseFloat(document.getElementById('soglia-surriscaldamento').value);
      const c = parseFloat(document.getElementById('tensione-cutoff').value);
      if (isNaN(s) || s < 25 || s > 75 || isNaN(c) || c < 2.5 || c > 4.5) { showToast('Soglie fuori intervallo consentito', true); return; }
      clearDirty(['soglia-surriscaldamento', 'tensione-cutoff']);
      const d = await api(`/api/emerg-cfg?maxTemp=${s}&cutoffV=${c}`);
      if (d) { aggiornaInterfaccia(d); showToast('Soglie di sicurezza aggiornate'); }
    }

    async function toggleNotteAuto() { if (richiedeSblocco()) return; const d = await api('/api/notte-cfg?toggle=1'); if (d) { aggiornaInterfaccia(d); showToast(d.notteAuto ? 'Sospensione notturna ON' : 'Sospensione notturna OFF'); } }
    async function resetNotteBase() { if (richiedeSblocco()) return; clearDirty(['notte-inizio', 'notte-fine']); const d = await api('/api/notte-cfg?reset=1'); if (d) { aggiornaInterfaccia(d); showToast('Operativita 24h ripristinata'); } }
    async function salvaNotteCfg() {
      if (richiedeSblocco()) return;
      const i = parseInt(document.getElementById('notte-inizio').value, 10), f = parseInt(document.getElementById('notte-fine').value, 10);
      if (isNaN(i) || isNaN(f) || i < 0 || i > 23 || f < 0 || f > 23) { showToast('Inserisci ore valide tra 0 e 23', true); return; }
      clearDirty(['notte-inizio', 'notte-fine']);
      const d = await api(`/api/notte-cfg?inizio=${i}&fine=${f}`);
      if (d) { aggiornaInterfaccia(d); showToast(`Fascia notturna: ${pad2(d.notteInizio)}:00 – ${pad2(d.notteFine)}:00`); }
    }

    async function toggleSoilAuto() { if (richiedeSblocco()) return; const d = await api('/api/soil-cfg?toggle=1'); if (d) { aggiornaInterfaccia(d); showToast(d.soilAuto ? 'Irrigazione automatica ON' : 'Irrigazione automatica OFF'); } }
    async function salvaSoilTarget() {
      if (richiedeSblocco()) return;
      const intMin = parseFloat(document.getElementById('soil-intervallo-min').value), durMin = parseFloat(document.getElementById('soil-durata-min').value);
      const t = parseFloat(document.getElementById('soil-target').value), p = parseFloat(document.getElementById('soil-pausa-ore').value);
      if (isNaN(intMin) || intMin < 1 || intMin > 1440 || isNaN(durMin) || durMin < 0.5 || durMin > 120 || isNaN(t) || t < 5 || t > 100 || isNaN(p) || p < 0.5 || p > 72) {
        showToast('Controlla intervallo, durata pompa, target e pausa', true); return;
      }
      clearDirty(['soil-intervallo-min', 'soil-durata-min', 'soil-target', 'soil-pausa-ore']);
      const d = await api(`/api/soil-cfg?intervalloMin=${intMin}&durataMin=${durMin}&target=${t}&pausa=${p}`);
      if (d) { aggiornaInterfaccia(d); showToast('Impostazioni terreno salvate'); }
    }
    async function leggiSoilOra() { if (richiedeSblocco()) return; const d = await api('/api/soil-cfg?leggiOra=1'); if (d) { aggiornaInterfaccia(d); showToast(`Umidita terreno letta: ${d.soil}%`); } }

    async function salvaSoglie() {
      if (richiedeSblocco()) return;
      const t = parseFloat(document.getElementById('soglia-temp').value), h = parseFloat(document.getElementById('soglia-hum').value);
      if (isNaN(t) || t < 5 || t > 60 || isNaN(h) || h < 10 || h > 100) { showToast('Valori clima fuori intervallo', true); return; }
      clearDirty(['soglia-temp', 'soglia-hum']);
      const d = await api(`/api/soglie?temp=${t}&hum=${h}`);
      if (d) { aggiornaInterfaccia(d); showToast('Soglie clima salvate'); }
    }

    async function aggiungiSensore() {
      if (richiedeSblocco()) return;
      const nome = document.getElementById('sns-nome').value.trim(), pin = parseInt(document.getElementById('sns-pin').value, 10), tipo = document.getElementById('sns-tipo').value;
      const minR = parseInt(document.getElementById('sns-min').value, 10) || 0, maxR = parseInt(document.getElementById('sns-max').value, 10) || 4095;
      if (!nome || isNaN(pin) || pin < 0 || pin > 39) { showToast('Inserisci nome e GPIO (0-39)', true); return; }
      const d = await api(`/api/add-sns?nome=${encodeURIComponent(nome)}&pin=${pin}&tipo=${encodeURIComponent(tipo)}&min=${minR}&max=${maxR}`);
      if (d) { aggiornaInterfaccia(d); document.getElementById('sns-nome').value = ''; document.getElementById('sns-pin').value = ''; showToast(`Sensore "${nome}" aggiunto`); }
    }

    async function aggiungiBottone() {
      if (richiedeSblocco()) return;
      const nome = document.getElementById('nuovo-nome').value.trim(), pin = parseInt(document.getElementById('nuovo-pin').value, 10);
      if (!nome || isNaN(pin) || pin < 0 || pin > 33) { showToast('Inserisci nome e GPIO valido (0-33)', true); return; }
      const d = await api(`/api/add-btn?nome=${encodeURIComponent(nome)}&pin=${pin}`);
      if (d) { aggiornaInterfaccia(d); document.getElementById('nuovo-nome').value = ''; document.getElementById('nuovo-pin').value = ''; showToast(`Attuatore "${nome}" aggiunto`); }
    }

    function apriModalSensore(idx) {
      if (richiedeSblocco() || !ultimoStato) return;
      const s = (ultimoStato.sensoriExtra || []).find((x) => x.idx === idx);
      if (!s) return;
      modalCtx = { type: 'sns', idx };
      document.getElementById('modal-title').innerText = 'Modifica Sensore';
      document.getElementById('modal-body').innerHTML = `
        <div class="field" style="margin-bottom:10px;"><label>Nome Sensore</label><input type="text" id="md-nome" maxlength="28" value="${escHtml(s.nome)}"></div>
        <div class="form-row">
          <div class="field"><label>Pin GPIO (0–39)</label><input type="number" id="md-pin" min="0" max="39" value="${s.pin}"></div>
          <div class="field"><label>Tipo</label>
            <select id="md-tipo">
              <option value="pct" ${s.tipo==='pct'?'selected':''}>Analogico (%)</option>
              <option value="raw" ${s.tipo==='raw'?'selected':''}>Grezzo (0-4095)</option>
              <option value="dig" ${s.tipo==='dig'?'selected':''}>Digitale</option>
            </select>
          </div>
        </div>
        <div class="form-row" style="margin-bottom:0;">
          <div class="field"><label>Min ADC (0%)</label><input type="number" id="md-min" min="0" max="4095" value="${s.minRaw}"></div>
          <div class="field"><label>Max ADC (100%)</label><input type="number" id="md-max" min="0" max="4095" value="${s.maxRaw}"></div>
        </div>
      `;
      document.getElementById('edit-modal').classList.add('open');
    }

    function apriModalBottone(idx) {
      if (richiedeSblocco() || !ultimoStato) return;
      const b = (ultimoStato.bottoniExtra || []).find((x) => x.idx === idx);
      if (!b) return;
      modalCtx = { type: 'btn', idx };
      document.getElementById('modal-title').innerText = 'Modifica Attuatore';
      document.getElementById('modal-body').innerHTML = `
        <div class="field" style="margin-bottom:10px;"><label>Nome Attuatore</label><input type="text" id="md-nome" maxlength="28" value="${escHtml(b.nome)}"></div>
        <div class="field"><label>Pin GPIO (0–33)</label><input type="number" id="md-pin" min="0" max="33" value="${b.pin}"></div>
      `;
      document.getElementById('edit-modal').classList.add('open');
    }

    function chiudiModal() { modalCtx = null; document.getElementById('edit-modal').classList.remove('open'); }

    async function confermaModal() {
      if (richiedeSblocco() || !modalCtx) return;
      const nome = document.getElementById('md-nome').value.trim(), pin = parseInt(document.getElementById('md-pin').value, 10);
      if (!nome || isNaN(pin)) { showToast('Compila nome e pin', true); return; }

      if (modalCtx.type === 'sns') {
        const tipo = document.getElementById('md-tipo').value, minR = parseInt(document.getElementById('md-min').value, 10) || 0, maxR = parseInt(document.getElementById('md-max').value, 10) || 4095;
        const d = await api(`/api/edit-sns?idx=${modalCtx.idx}&nome=${encodeURIComponent(nome)}&pin=${pin}&tipo=${encodeURIComponent(tipo)}&min=${minR}&max=${maxR}`);
        if (d) { aggiornaInterfaccia(d); showToast('Sensore aggiornato'); }
      } else {
        const d = await api(`/api/edit-btn?idx=${modalCtx.idx}&nome=${encodeURIComponent(nome)}&pin=${pin}`);
        if (d) { aggiornaInterfaccia(d); showToast('Attuatore aggiornato'); }
      }
      chiudiModal();
    }

    async function spostaSensore(idx, dir) { if (richiedeSblocco()) return; const d = await api(`/api/move-sns?idx=${idx}&dir=${dir}`); if (d) aggiornaInterfaccia(d); }
    async function eliminaSensore(idx) {
      if (richiedeSblocco()) return;
      if (!confirm('Eliminare questo sensore personalizzato?')) return;
      const d = await api('/api/del-sns?idx=' + idx);
      if (d) { aggiornaInterfaccia(d); showToast('Sensore rimosso'); }
    }

    async function spostaBottone(idx, dir) { if (richiedeSblocco()) return; const d = await api(`/api/move-btn?idx=${idx}&dir=${dir}`); if (d) aggiornaInterfaccia(d); }
    async function eliminaBottone(idx) {
      if (richiedeSblocco()) return;
      if (!confirm('Eliminare questo attuatore personalizzato?')) return;
      const d = await api('/api/del-btn?idx=' + idx);
      if (d) { aggiornaInterfaccia(d); showToast('Attuatore rimosso'); }
    }

    aggiornaVisibilitaCalibrazione();
    aggiornaBottoneModalitaMeteo(caricaCfgMeteo());
    caricaStatoSbloccoDispositivo();
    caricaDati();
    caricaMeteoPosizione(false);
    setInterval(caricaDati, 2000);
    setInterval(() => caricaMeteoPosizione(false), 60 * 60 * 1000);
  </script>
</body>
</html>
)rawliteral";

void handleDownloadHtml() {
  String html = FPSTR(index_html);
  html.replace("__SERRA_BASE_URL__", getHostBaseUrl());
  server.sendHeader("Content-Disposition", "attachment; filename=\"serra-smart.html\"");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/html; charset=utf-8", html);
}

void setup() {
  Serial.begin(115200);
  Serial.println("Avvio Serra Smart OS...");
  const int outs[] = {PIN_POMPA, PIN_POMPA2, PIN_POMPA_TRAVASO, PIN_LUCE, PIN_VENTOLA, PIN_RELE_BATTERIA};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }

  caricaConfigNvs();
  caricaWifiNvs();
  caricaBottoniPersonalizzati();
  caricaSensoriPersonalizzati();
  dht.begin();

  impostaLineaBatteria(batteriaAusiliariaOn);
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_TRIG2, OUTPUT); pinMode(PIN_ECHO2, INPUT);
  pinMode(PIN_BATTERIA, INPUT);
  analogSetPinAttenuation(PIN_BATTERIA, ADC_11db);

  avviaConnessioneWifi();
  Serial.print("WiFi status: ");
  Serial.print(WiFi.status());
  Serial.print(" | IP: ");
  Serial.print(WiFi.localIP());
  Serial.print(" | AP: ");
  Serial.println(apAttivo);
  sincronizzaOraNtp();

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", index_html); });
  server.on("/download.html", HTTP_GET, handleDownloadHtml);
  server.on("/api/dati", HTTP_GET, sendJson);
  server.on("/api/wifi-cfg", HTTP_GET, handleWifiCfg);
  server.on("/api/cisterne-cfg", HTTP_GET, handleCisterneCfg);
  server.on("/api/emerg-cfg", HTTP_GET, handleEmergCfg);
  server.on("/api/notte-cfg", HTTP_GET, handleNotteCfg);
  server.on("/api/soil-cfg", HTTP_GET, handleSoilCfg);
  server.on("/api/soglie", HTTP_GET, handleSoglie);
  server.on("/api/add-sns", HTTP_GET, handleAddSns);
  server.on("/api/edit-sns", HTTP_GET, handleEditSns);
  server.on("/api/move-sns", HTTP_GET, handleMoveSns);
  server.on("/api/del-sns", HTTP_GET, handleDelSns);
  server.on("/api/add-btn", HTTP_GET, handleAddBtn);
  server.on("/api/edit-btn", HTTP_GET, handleEditBtn);
  server.on("/api/move-btn", HTTP_GET, handleMoveBtn);
  server.on("/api/del-btn", HTTP_GET, handleDelBtn);
  server.on("/api/toggle-extra", HTTP_GET, handleToggleExtra);
  server.on("/api/toggle", HTTP_GET, handleToggle);
  server.onNotFound([]() {
    if (apAttivo) {
      server.sendHeader("Location", "http://192.168.4.1/", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(404, "text/plain", "Not found");
    }
  });
  server.begin();

  aggiornaBatteriaAusiliaria();
  aggiornaStatoNotte();
  aggiornaClimaEVentola();
  aggiornaLivelloAcqua();
}

void loop() {
  if (apAttivo) dnsServer.processNextRequest();
  server.handleClient();

  if (riconnessioneWifiRichiesta) {
    riconnessioneWifiRichiesta = false;
    WiFi.disconnect();
    WiFi.begin(wifiSsid, wifiPass);
    ultimoTentativoWifiMs = millis();
  }

  gestisciWatchdogWifi();

  unsigned long ora = millis();
  if (WiFi.status() == WL_CONNECTED && ((ora - ultimoSyncNtpMs) >= (6UL * 60UL * 60UL * 1000UL))) {
    ultimoSyncNtpMs = ora;
    sincronizzaOraNtp();
  }

  gestisciFirebaseSync();
  if ((ora - ultimoControlloMs) >= CONTROLLO_MS) {
    ultimoControlloMs = ora;
    aggiornaBatteriaAusiliaria();
    aggiornaStatoNotte();
    aggiornaClimaEVentola();
    aggiornaLivelloAcqua();
  }
  if (WiFi.status() != WL_CONNECTED) {
  Serial.println("Firebase skip: WiFi non connesso");
  return;
  }
}
