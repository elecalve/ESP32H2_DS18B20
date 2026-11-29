/**
 * ============================================================
 *  DS18B20 → Zigbee End Device  —  VERSION DE TEST (SANS MISE EN VEILLE)
 *  ESP32-H2  —  Arduino IDE  —  Core ESP32 3.3.x
 * ============================================================
 *
 *  BUT
 *  ---
 *  Banc d'essai pour valider la sonde DS18B20 et les clusters Zigbee
 *  (température, configuration d'alimentation...) AVANT d'utiliser la
 *  version "Sleepy" sur piles.
 *
 *  DIFFÉRENCES AVEC LA VERSION "SLEEPY"
 *  ------------------------------------
 *    - AUCUNE mise en veille : la carte reste éveillée et connectée au réseau.
 *      Le coordinateur peut donc l'interroger à tout moment (lecture d'attributs,
 *      configuration des rapports...). Consommation : plusieurs dizaines de mA,
 *      à alimenter par l'USB, PAS à laisser sur piles.
 *    - Mesure toutes les MEASURE_INTERVAL_S secondes (10 s) au lieu de 5 min.
 *    - Par défaut, la température est envoyée à CHAQUE mesure (SEND_EVERY_MEASURE).
 *      Mettre 0 pour tester la logique "sur variation ou toutes les 60 s".
 *    - Diagnostic de la sonde au démarrage : code ROM, famille, CRC.
 *    - Messages détaillés sur le moniteur série (115200 bauds).
 *    - Le modèle Zigbee est le même que la version "Sleepy" : le même convertisseur
 *      Zigbee2MQTT convient, et l'appareil n'a pas besoin d'être réappairé quand
 *      vous passerez à la version "Sleepy".
 *
 *  CÂBLAGE
 *  -------
 *    DS18B20 rouge  (VCC)  → 3V3
 *    DS18B20 noir   (GND)  → GND
 *    DS18B20 jaune  (DATA) → GPIO2   + résistance 4,7 kΩ entre DATA et 3V3
 *    UNE SEULE sonde à la fois sur le bus (commande "Skip ROM"). Pour tester
 *    plusieurs sondes, branchez-les l'une après l'autre : le diagnostic du
 *    démarrage affiche le code ROM unique de chacune.
 *
 *  RÉGLAGES ARDUINO IDE
 *  --------------------
 *    Outils → Carte            : ESP32H2 Dev Module
 *    Outils → Partition Scheme : Zigbee 4MB with spiffs
 *    Outils → Zigbee Mode      : Zigbee ED (end device)
 *
 *  EFFACER LE RÉSEAU ZIGBEE MÉMORISÉ (réappairage)
 *  ------------------------------------------------
 *    ATTENTION : ne maintenez PAS le bouton BOOT pendant la mise sous tension ou le
 *    reset : sur ESP32-H2, GPIO9 (BOOT) à l'état bas au démarrage active le mode
 *    TÉLÉCHARGEMENT et le programme ne se lance pas.
 *      a) Au démarrage : le message "Pour EFFACER le reseau..." apparaît ; appuyez sur
 *         BOOT APRÈS le démarrage et maintenez 3 s pendant les 8 s qui suivent.
 *      b) En fonctionnement : maintenez BOOT 5 s.
 *    Supprimez aussi l'appareil dans Zigbee2MQTT / ZHA avant de le réappairer.
 *
 *  TESTER LES CLUSTERS
 *  -------------------
 *    - Zigbee2MQTT : page de l'appareil → onglets "Exposés", "Clusters", "Rapports"
 *      (selon votre version). ZHA : appareil → "Gérer les clusters".
 *    - Cluster 0x0402 (Temperature Measurement), attribut 0x0000 (MeasuredValue) :
 *      la valeur est en centièmes de °C (2137 = 21,37 °C).
 *    - Cluster 0x0001 (Power Configuration) : niveau et tension de pile.
 *      Sans pont diviseur (BATTERY_MONITOR 0), ces valeurs sont FIXES (100 %, 3,3 V) :
 *      elles servent seulement à vérifier que le cluster existe.
 * ============================================================
 */

#ifndef ZIGBEE_MODE_ED
  #error "Outils -> Zigbee Mode -> Zigbee ED (end device)"
#endif

#include "Zigbee.h"
#include "driver/gpio.h"
#include <math.h>
#include <string.h>

// ============================================================
//  CONFIGURATION
// ============================================================

#define DEBUG_SERIAL        1       // 1 = messages sur le moniteur série

// ── Broches ─────────────────────────────────────────────────
#define ONEWIRE_GPIO        2       // DATA du DS18B20 ("D2"). GPIO2 est une broche de "strapping" sur ESP32-H2 :
                                    // si le démarrage ou le téléversement devient capricieux, utilisez GPIO4 ou 5.
#define BOOT_BUTTON_GPIO    9       // Bouton BOOT de la carte
#define BATT_ADC_GPIO       4       // Entrée ADC pour la mesure de pile (GPIO1..GPIO5 sur H2)

// ── Rythme de test ──────────────────────────────────────────
#define MEASURE_INTERVAL_S  10UL    // Une mesure toutes les 10 s
#define SEND_EVERY_MEASURE  1       // 1 = envoi à chaque mesure ; 0 = envoi sur variation ou "signe de vie"
#define TEMP_DELTA_C        0.1f    // (si SEND_EVERY_MEASURE 0) envoi si |T - T_dernier_envoi| >= 0,1 °C
#define MAX_SILENCE_S       60UL    // (si SEND_EVERY_MEASURE 0) envoi forcé au moins toutes les 60 s

// ── DS18B20 ─────────────────────────────────────────────────
#define DS_RESOLUTION_BITS  11      // 9, 10, 11 ou 12 bits  (0,5 / 0,25 / 0,125 / 0,0625 °C)

// ── Zigbee ──────────────────────────────────────────────────
#define MODELE_ZIGBEE       "DS18B20-ZB"   // Identique à la version "Sleepy"
#define TEMP_ENDPOINT       10
#define ZB_JOIN_TIMEOUT_MS  60000UL // Délai maximal pour rejoindre le réseau au démarrage
#define ZB_AFTER_JOIN_MS    1000UL  // Pause après la connexion avant la 1re émission
#define BOOT_WINDOW_MS      8000UL  // Fenêtre, après le démarrage, pour demander l'effacement du réseau
#define BOOT_HOLD_START_MS  3000UL  // Maintien de BOOT pendant cette fenêtre
#define BOOT_HOLD_RUN_MS    5000UL  // Maintien de BOOT en fonctionnement

// ── Mesure de pile (optionnelle) ────────────────────────────
#define BATTERY_MONITOR     0       // 1 = pont diviseur sur BATT_ADC_GPIO ; 0 = valeurs fixes (100 %, 3,3 V)
#define BATT_DIVIDER        2.0f    // Rapport du pont (2 × 1 MΩ → 2.0)
#define BATT_EMPTY_MV       3000    // Tension considérée comme 0 %
#define BATT_FULL_MV        4150    // Tension considérée comme 100 %

// ============================================================
//  ÉTAT DU PROGRAMME
// ============================================================

ZigbeeTempSensor zbTemp(TEMP_ENDPOINT);

static float    lastSentTemp  = NAN;   // Dernière température envoyée
static uint32_t lastSendMs    = 0;     // Instant du dernier envoi
static uint32_t lastMeasureMs = 0;     // Instant de la dernière mesure
static uint32_t nbCycles = 0, nbMesuresOk = 0, nbMesuresErr = 0, nbEnvois = 0;
static bool     bootDown      = false; // Suivi du bouton BOOT en fonctionnement
static uint32_t bootDownSince = 0;

#if DEBUG_SERIAL
  #define LOG(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG(...) do {} while (0)
#endif

// ============================================================
//  1-WIRE "MAISON" (la bibliothèque OneWire ne compile pas sur ESP32-H2)
// ============================================================
// Broche en collecteur ouvert avec lecture : écrire 0 tire la ligne à GND, écrire 1 la RELÂCHE
// (la résistance de 4,7 kΩ la remonte à 3V3). Durées du mode "standard speed" de la spécification Maxim.
// Ici le Zigbee fonctionne en arrière-plan : chaque créneau de bit (moins de 70 µs) est protégé par
// noInterrupts(). La trame est de plus validée par un CRC, et la mesure est refaite en cas d'échec.

static const gpio_num_t OW_PIN = (gpio_num_t)ONEWIRE_GPIO;

static void ow_init() {
  gpio_config_t io;
  memset(&io, 0, sizeof(io));
  io.pin_bit_mask = 1ULL << ONEWIRE_GPIO;
  io.mode         = GPIO_MODE_INPUT_OUTPUT_OD;
  io.pull_up_en   = GPIO_PULLUP_DISABLE;     // pull-up EXTERNE 4,7 kΩ
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&io);
  gpio_set_level(OW_PIN, 1);                 // ligne relâchée
}

static inline void ow_low()     { gpio_set_level(OW_PIN, 0); }
static inline void ow_release() { gpio_set_level(OW_PIN, 1); }
static inline int  ow_read()    { return gpio_get_level(OW_PIN); }

// Impulsion de reset + détection de présence. Retourne true si une sonde répond.
static bool ow_reset() {
  ow_release();
  for (int i = 0; ow_read() == 0; i++) {     // la ligne doit être haute (sinon court-circuit / pull-up absente)
    if (i >= 125) return false;
    delayMicroseconds(2);
  }
  ow_low();
  delayMicroseconds(480);                    // impulsion de reset : >= 480 µs
  noInterrupts();
  ow_release();
  delayMicroseconds(70);                     // la sonde répond entre 15 et 60 µs, pendant 60-240 µs
  bool present = (ow_read() == 0);
  interrupts();
  delayMicroseconds(410);                    // fin du créneau de reset (total >= 960 µs)
  return present;
}

static void ow_write_bit(int bit) {
  noInterrupts();
  ow_low();
  if (bit) {                                 // "1" : ligne basse ~10 µs puis relâchée
    delayMicroseconds(10);
    ow_release();
    delayMicroseconds(55);
  } else {                                   // "0" : ligne basse ~65 µs
    delayMicroseconds(65);
    ow_release();
    delayMicroseconds(5);
  }
  interrupts();
}

static int ow_read_bit() {
  noInterrupts();
  ow_low();
  delayMicroseconds(3);                      // amorce le créneau de lecture
  ow_release();
  delayMicroseconds(8);                      // la sonde maintient la ligne basse pour un "0"
  int bit = ow_read();                       // échantillonnage ~11-13 µs après le front descendant
                                             // (la sonde ne garantit la donnée que 15 µs : on garde de la marge)
  interrupts();
  delayMicroseconds(55);                     // fin du créneau (>= 60 µs au total)
  return bit;
}

static void ow_write_byte(uint8_t v) {
  for (uint8_t i = 0; i < 8; i++) { ow_write_bit(v & 1); v >>= 1; }   // bit de poids faible en premier
}

static uint8_t ow_read_byte() {
  uint8_t v = 0;
  for (uint8_t i = 0; i < 8; i++) { if (ow_read_bit()) v |= (uint8_t)(1u << i); }
  return v;
}

// CRC-8 Dallas/Maxim (polynôme x^8 + x^5 + x^4 + 1, forme réfléchie 0x8C)
static uint8_t ow_crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    uint8_t in = *data++;
    for (uint8_t i = 0; i < 8; i++) {
      uint8_t mix = (crc ^ in) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      in >>= 1;
    }
  }
  return crc;
}

// ============================================================
//  DS18B20
// ============================================================

#define DS_CMD_READ_ROM      0x33   // lit le code ROM (valable avec UNE seule sonde sur le bus)
#define DS_CMD_SKIP_ROM      0xCC   // une seule sonde sur le bus : pas besoin de son adresse
#define DS_CMD_CONVERT_T     0x44
#define DS_CMD_WRITE_SCRATCH 0x4E
#define DS_CMD_READ_SCRATCH  0xBE

// Octet de configuration : bits R1 R0 = résolution, les autres bits valent 1
//   9 bits = 0x1F, 10 bits = 0x3F, 11 bits = 0x5F, 12 bits = 0x7F
#define DS_CONFIG_BYTE   ((uint8_t)(0x1F | (((DS_RESOLUTION_BITS) - 9) << 5)))
#define DS_CONVERSION_MS (94u << ((DS_RESOLUTION_BITS) - 9))        // 94, 188, 376, 752 ms (maxi du datasheet)

// Convertit les 2 octets du scratchpad en °C. 1 LSB = 1/16 °C (les bits inutilisés à basse résolution sont à 0).
static float ds_raw_to_celsius(uint8_t lsb, uint8_t msb) {
  int16_t raw = (int16_t)(((uint16_t)msb << 8) | lsb);
  return raw / 16.0f;
}

// Lit le code ROM de 64 bits : famille (1 octet), numéro de série (6 octets), CRC (1 octet).
// Retourne false si aucune sonde ne répond ou si le CRC est faux (plusieurs sondes sur le bus : octets mélangés).
static bool ds18b20_read_rom(uint8_t rom[8]) {
  if (!ow_reset()) return false;
  ow_write_byte(DS_CMD_READ_ROM);
  for (uint8_t i = 0; i < 8; i++) rom[i] = ow_read_byte();
  return ow_crc8(rom, 7) == rom[7];
}

static const char *ds_family_name(uint8_t family) {
  switch (family) {
    case 0x28: return "DS18B20";
    case 0x22: return "DS1822";
    case 0x10: return "DS18S20/DS1820 (format different : NON pris en charge par ce programme)";
    default:   return "inconnue";
  }
}

// Lance une mesure complète. Retourne true et remplit tempC si tout est valide (présence + CRC + valeur plausible).
static bool ds18b20_read(float &tempC) {
  // 1) Régler la résolution (écrit TH, TL, config dans la RAM de la sonde ; refait à chaque mesure)
  if (!ow_reset()) return false;
  ow_write_byte(DS_CMD_SKIP_ROM);
  ow_write_byte(DS_CMD_WRITE_SCRATCH);
  ow_write_byte(0x00);                       // TH (alarme haute, inutilisée)
  ow_write_byte(0x00);                       // TL (alarme basse, inutilisée)
  ow_write_byte(DS_CONFIG_BYTE);

  // 2) Lancer la conversion et attendre qu'elle se termine
  if (!ow_reset()) return false;
  ow_write_byte(DS_CMD_SKIP_ROM);
  ow_write_byte(DS_CMD_CONVERT_T);
  delay(DS_CONVERSION_MS + 10);              // alimentation normale (3 fils) : on attend simplement

  // 3) Lire le scratchpad : 9 octets, le dernier est le CRC des 8 premiers
  if (!ow_reset()) return false;
  ow_write_byte(DS_CMD_SKIP_ROM);
  ow_write_byte(DS_CMD_READ_SCRATCH);
  uint8_t sp[9];
  for (uint8_t i = 0; i < 9; i++) sp[i] = ow_read_byte();
  if (ow_crc8(sp, 8) != sp[8]) return false; // trame corrompue

  // 4) La sonde renvoie 85,00 °C (0x0550) tant qu'aucune conversion n'a abouti : on le rejette
  if (sp[0] == 0x50 && sp[1] == 0x05) return false;

  float t = ds_raw_to_celsius(sp[0], sp[1]);
  if (t < -55.0f || t > 125.0f) return false;
  tempC = t;
  return true;
}

// Plusieurs tentatives : une mesure ratée ne doit pas coûter un cycle entier.
static bool ds18b20_read_retry(float &tempC) {
  for (int essai = 0; essai < 3; essai++) {
    if (ds18b20_read(tempC)) return true;
    delay(20);
  }
  return false;
}

// Diagnostic de la sonde, affiché au démarrage (avant le démarrage du Zigbee).
static void probe_report() {
  uint8_t rom[8];
  if (!ds18b20_read_rom(rom)) {
    LOG("[Sonde] AUCUNE reponse valide : verifiez le cablage, la resistance de 4,7 kOhm entre DATA et 3V3,\n");
    LOG("        et qu'il n'y a qu'UNE sonde sur le bus (le code ROM n'est lisible qu'avec une seule sonde).\n");
    return;
  }
  LOG("[Sonde] Code ROM : %02X-%02X%02X%02X%02X%02X%02X  (CRC %02X valide)\n",
      rom[0], rom[6], rom[5], rom[4], rom[3], rom[2], rom[1], rom[7]);
  LOG("[Sonde] Famille 0x%02X : %s\n", rom[0], ds_family_name(rom[0]));
  float t = NAN;
  if (ds18b20_read_retry(t)) LOG("[Sonde] Premiere mesure : %.3f C (resolution %d bits, conversion %u ms)\n",
                                 t, (int)(DS_RESOLUTION_BITS), (unsigned)DS_CONVERSION_MS);
  else                       LOG("[Sonde] La mesure a echoue (CRC invalide ou valeur 85 C de mise sous tension)\n");
}

// ============================================================
//  PILE
// ============================================================

static float read_battery_volts() {
#if BATTERY_MONITOR
  pinMode(BATT_ADC_GPIO, INPUT);
  uint32_t acc = 0;
  for (int i = 0; i < 8; i++) acc += analogReadMilliVolts(BATT_ADC_GPIO);   // 8 lectures moyennées
  return (acc / 8.0f / 1000.0f) * BATT_DIVIDER;
#else
  return 3.3f;                               // valeur fixe : pas de mesure réelle
#endif
}

static uint8_t battery_percent(float volts) {
#if BATTERY_MONITOR
  float mv  = volts * 1000.0f;
  float pct = (mv - BATT_EMPTY_MV) * 100.0f / (float)(BATT_FULL_MV - BATT_EMPTY_MV);
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return (uint8_t)(pct + 0.5f);
#else
  (void)volts;
  return 100;
#endif
}

// ============================================================
//  DÉCISION D'ÉMISSION
// ============================================================

static bool should_send(float t, uint32_t nowMs) {
#if SEND_EVERY_MEASURE
  (void)t; (void)nowMs;
  return true;
#else
  if (isnan(lastSentTemp))                                  return true;   // rien envoyé jusqu'ici
  if (fabsf(t - lastSentTemp) >= TEMP_DELTA_C)              return true;   // la température a bougé
  if ((uint32_t)(nowMs - lastSendMs) >= MAX_SILENCE_S * 1000UL) return true;   // "signe de vie" périodique
  return false;
#endif
}

// ============================================================
//  ZIGBEE
// ============================================================

// Après le démarrage, laisse un court instant pour demander l'effacement du réseau mémorisé.
static bool ask_erase_network() {
  pinMode(BOOT_BUTTON_GPIO, INPUT_PULLUP);
  LOG("[Reseau] Pour EFFACER le reseau Zigbee memorise : maintenez BOOT %lu s dans les %lu s qui suivent...\n",
      (unsigned long)(BOOT_HOLD_START_MS / 1000UL), (unsigned long)(BOOT_WINDOW_MS / 1000UL));
  uint32_t t0 = millis();
  uint32_t downSince = 0;
  bool down = false;
  while (millis() - t0 < BOOT_WINDOW_MS) {
    if (digitalRead(BOOT_BUTTON_GPIO) == LOW) {
      if (!down) { down = true; downSince = millis(); }
      if (millis() - downSince >= BOOT_HOLD_START_MS) return true;
    } else {
      down = false;
    }
    delay(20);
  }
  return false;
}

// Déclare l'appareil, démarre Zigbee et rejoint le réseau. Retourne true si connecté.
static bool zigbee_start(bool eraseNetwork) {
  float   vbat = read_battery_volts();
  uint8_t pct  = battery_percent(vbat);
  uint8_t v100 = (uint8_t)(vbat * 10.0f + 0.5f);          // tension en unités de 100 mV (3,6 V -> 36)

  // Description de l'appareil : doit être faite AVANT Zigbee.begin
  zbTemp.setManufacturerAndModel("DIY", MODELE_ZIGBEE);
  zbTemp.setMinMaxValue(-55.0f, 125.0f);                  // plage du DS18B20
  zbTemp.setTolerance(0.5f);                              // précision du DS18B20 : ±0,5 °C
  zbTemp.setPowerSource(ZB_POWER_SOURCE_BATTERY, pct, v100);   // cluster "Power Configuration"
  Zigbee.addEndpoint(&zbTemp);

  Zigbee.setTimeout(ZB_JOIN_TIMEOUT_MS);

  esp_zb_cfg_t cfg = ZIGBEE_DEFAULT_ED_CONFIG();
  LOG("[Zigbee] Demarrage%s (delai max %lu s)...\n", eraseNetwork ? " avec EFFACEMENT du reseau" : "",
      (unsigned long)(ZB_JOIN_TIMEOUT_MS / 1000UL));
  if (!Zigbee.begin(&cfg, eraseNetwork)) return false;

  uint32_t t0 = millis();
  while (!Zigbee.connected()) {
    if (millis() - t0 > 5000UL) return false;
    delay(50);
  }
  delay(ZB_AFTER_JOIN_MS);                                // laisse la liaison avec le parent se stabiliser
  return true;
}

// Envoie la température (et la pile si elle est mesurée).
static void send_temperature(float t, uint32_t nowMs) {
  zbTemp.setTemperature(t);
  zbTemp.report();
#if BATTERY_MONITOR
  float   vbat = read_battery_volts();
  uint8_t pct  = battery_percent(vbat);
  zbTemp.setBatteryPercentage(pct);
  zbTemp.setBatteryVoltage((uint8_t)(vbat * 10.0f + 0.5f));
  zbTemp.reportBatteryPercentage();
  LOG("        pile : %.2f V (%u %%)\n", vbat, pct);
#endif
  lastSentTemp = t;
  lastSendMs   = nowMs;
  nbEnvois++;
}

// ============================================================
//  MESURE PÉRIODIQUE
// ============================================================

static void measure_and_report(uint32_t nowMs) {
  nbCycles++;
  float t = NAN;
  uint32_t t0 = millis();
  bool ok = ds18b20_read_retry(t);
  uint32_t duree = millis() - t0;

  if (!ok) {
    nbMesuresErr++;
    LOG("[#%lu] ERREUR de mesure (%lu ms) | mesures OK %lu / erreurs %lu\n",
        (unsigned long)nbCycles, (unsigned long)duree, (unsigned long)nbMesuresOk, (unsigned long)nbMesuresErr);
    return;
  }
  nbMesuresOk++;

  bool connecte = Zigbee.connected();
  bool envoyer  = should_send(t, nowMs);
  LOG("[#%lu] %.3f C (mesure %lu ms) | %s | %s\n", (unsigned long)nbCycles, t, (unsigned long)duree,
      connecte ? "Zigbee connecte" : "Zigbee NON connecte",
      envoyer ? "envoi" : "pas d'envoi (variation faible)");

  if (envoyer && connecte) {
    send_temperature(t, nowMs);
    LOG("        envoye (envois %lu | mesures OK %lu / erreurs %lu)\n",
        (unsigned long)nbEnvois, (unsigned long)nbMesuresOk, (unsigned long)nbMesuresErr);
  }
}

// Maintenir BOOT en fonctionnement pendant BOOT_HOLD_RUN_MS : efface le réseau Zigbee et redémarre.
static void poll_boot_button() {
  if (digitalRead(BOOT_BUTTON_GPIO) == LOW) {
    if (!bootDown) { bootDown = true; bootDownSince = millis(); }
    else if (millis() - bootDownSince >= BOOT_HOLD_RUN_MS) {
      LOG("[Reseau] BOOT maintenu : effacement du reseau Zigbee et redemarrage...\n");
      delay(200);
      Zigbee.factoryReset(true);
      bootDown = false;
    }
  } else {
    bootDown = false;
  }
}

// ============================================================
//  PROGRAMME PRINCIPAL
// ============================================================

void setup() {
#if DEBUG_SERIAL
  Serial.begin(115200);
  delay(300);
#endif
  LOG("\n==========================================\n");
  LOG("  DS18B20 -> Zigbee  ESP32-H2  VERSION DE TEST (sans veille)\n");
  LOG("  Modele Zigbee : %s | mesure toutes les %lu s | envoi %s\n", MODELE_ZIGBEE,
      (unsigned long)MEASURE_INTERVAL_S, SEND_EVERY_MEASURE ? "a chaque mesure" : "sur variation / signe de vie");
  LOG("==========================================\n");

  // 1) Sonde : diagnostic avant le démarrage du Zigbee
  ow_init();
  probe_report();

  // 2) Réseau : effacement éventuel puis connexion
  bool eraseNetwork = ask_erase_network();
  if (!zigbee_start(eraseNetwork)) {
    LOG("[Zigbee] ECHEC (coordinateur en mode 'permettre de joindre' ? reseau a effacer ?). Redemarrage dans 5 s...\n");
    delay(5000);
    ESP.restart();
  }
  LOG("[Zigbee] Connecte au reseau. Les mesures commencent.\n");
  lastMeasureMs = millis() - MEASURE_INTERVAL_S * 1000UL;   // première mesure tout de suite
}

void loop() {
  poll_boot_button();
  uint32_t now = millis();
  if ((uint32_t)(now - lastMeasureMs) >= MEASURE_INTERVAL_S * 1000UL) {
    lastMeasureMs = now;
    measure_and_report(now);
  }
  delay(20);
}
