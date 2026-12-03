// DA : 2384980

#include <MeAuriga.h>
#include <Wire.h>
#include <Adafruit_seesaw.h>

// ===================== CONFIGURATION =====================
#define BAUD_RATE 115200
#define BLE_SUR_SERIAL2 0          
#define BLE_BAUD_RATE 115200

#define PULSE 9
#define RATIO 39.267
#define NB_IR 5

// Suivi de ligne 
const unsigned long PERIODE_PID_MS       = 10;
const int   SUIVI_VITESSE_BASE           = 60;
const float SUIVI_CORRECTION_MAX         = 32.0f;
const int   SUIVI_VITESSE_MAX            = 95;
const int   SUIVI_VITESSE_RECHERCHE      = 30;
const float SUIVI_SEUIL_COTE             = 1200.0f;
const unsigned long SUIVI_CONFIRM_FIN_MS = 120;
const unsigned long SUIVI_PERTE_COTE_MS  = 1500;
const unsigned long SUIVI_RECHERCHE_MS   = 3000;

const float SEUIL_BRUIT_NOIR      = 100.0f;
const float SEUIL_INTENSITE_LIGNE = 150.0f;
const float SEUIL_POIDS_LIGNE     = 20.0f;
const float KP_LIGNE = 0.026f, KI_LIGNE = 0.0f, KD_LIGNE = 0.00012f;

const int   VITESSE_ATTENTIF = 45;          
const float DIST_SIGNAL_CM   = 40.0f;       
const float DIST_DEMI_TOUR_CM = 12.0f;   
const unsigned long PERIODE_ULTRASON_MS = 50;  

// Pivots (labo 04)
const int   VITESSE_PIVOT = 60;
const float ANGLE_CALIBRATION = 360.0f;
const float ANGLE_DEMI_TOUR   = 180.0f;
const unsigned long TEMPS_MAX_CALIBRATION_MS = 10000;
const unsigned long TEMPS_MAX_PIVOT_MS       = 6000;

// ===================== ÉTATS =====================
enum Etat {
  ATTENTE         = 0,
  CALIBRATION     = 10,
  DEMARRAGE       = 20,
  RECHERCHE_LIGNE = 30,
  SUIVI_LIGNE     = 40,
  VIRAGE          = 50,
  APPROCHE_COLIS  = 60,
  DEMI_TOUR       = 70,
  ATTENTIF        = 80,
  VERIFICATION    = 90,
  STATIONNEMENT   = 100,
  MANUEL          = 110,
  TERMINE         = 120
};

enum ResultatSuivi { EN_COURS, FIN_DE_LIGNE, LIGNE_INTROUVABLE };

// ===================== MATÉRIEL =====================
MeEncoderOnBoard encoderLeft(SLOT1);
MeEncoderOnBoard encoderRight(SLOT2);
MeGyro gyro(0, 0x69);
MeUltrasonicSensor ultrason(PORT_10);
Adafruit_seesaw ss;

// ===================== VARIABLES =====================
unsigned long currentTime = 0;
Etat etat = ATTENTE;
bool entreeEtat = true;
unsigned long debutEtat = 0;

float distanceCm = 400;

// Capteur de ligne et calibration
bool lyneConnecte = false;
bool estCalibre = false;
int valeurs[NB_IR], valeursMin[NB_IR], valeursMax[NB_IR];

// PID et position de la ligne
float positionLigne = 0, correctionPID = 0;
float integrale = 0, erreurPrecedente = 0;
float positionFiltree = 0, deriveeFiltree = 0;
unsigned long dernierPID = 0;
bool premiereLecture = true;
bool ligneDetectee = false;

// Récupération quand la ligne est perdue
unsigned long debutPerteLigne = 0;
bool ligneDejaVue = false;
float dernierePosition = 0;
float derniereCorrectionValide = 0;

// Rotation au gyro 
float anglePrecedent = 0, angleCumule = 0;


void setup() {
  Serial.begin(BAUD_RATE);
#if BLE_SUR_SERIAL2
  Serial2.begin(BLE_BAUD_RATE);
#endif
  configurerEncodeurs();
  gyro.begin();
  arreterMoteurs();

  lyneConnecte = ss.begin();
  Serial.println(lyneConnecte ? "LyneTracker connecte !" : "Erreur de connexion au LyneTracker");
  for (int i = 0; i < NB_IR; i++) { valeurs[i] = 0; valeursMin[i] = 1023; valeursMax[i] = 0; }

  changerEtat(ATTENTE);
}

void loop() {
  currentTime = millis();
  gyro.update();
  lireCommandes();
  distanceTask(currentTime);
  machineEtat(currentTime);
}

// ===================== MACHINE À ÉTATS =====================
void changerEtat(Etat e) {
  arreterMoteurs();
  etat = e;
  entreeEtat = true;

  debutEtat = currentTime;
  Serial.print("etat = "); Serial.println((int)e);
}

void machineEtat(unsigned long ct) {
  switch (etat) {
    case ATTENTE:     etatAttente(ct);     break;
    case CALIBRATION: etatCalibration(ct); break;
    case SUIVI_LIGNE: etatSuiviLigne(ct);  break;
    case ATTENTIF:    etatAttentif(ct);    break;
    case DEMI_TOUR:   etatDemiTour(ct);    break;
    default:          arreterMoteurs();    break;   
  }
}

// ---- Attente ----
void etatAttente(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; arreterMoteurs(); }
}

// ---- 10 Calibration (360° en notant min/max — labo 04) ----
void etatCalibration(unsigned long ct) {
  if (entreeEtat) {
    entreeEtat = false;
    if (!lyneConnecte) {
      Serial.println("Calibration impossible : LyneTracker absent");
      changerEtat(ATTENTE);
      return;
    }
    estCalibre = false;
    for (int i = 0; i < NB_IR; i++) { valeursMin[i] = 1023; valeursMax[i] = 0; }
    gyro.begin();                
    gyro.update();
    anglePrecedent = gyro.getAngleZ();
    angleCumule = 0;
    Serial.println("Debut calibration");
  }

  lireCapteurs();
  for (int i = 0; i < NB_IR; i++) {
    if (valeurs[i] < valeursMin[i]) valeursMin[i] = valeurs[i];
    if (valeurs[i] > valeursMax[i]) valeursMax[i] = valeurs[i];
  }

  float angle = gyro.getAngleZ();
  if (isnan(angle) || isinf(angle)) {
    Serial.println("ERREUR : lecture gyroscope invalide");
    changerEtat(ATTENTE);
    return;
  }
  angleCumule += ecartAngle(angle, anglePrecedent);  
  anglePrecedent = angle;

  if (fabs(angleCumule) >= ANGLE_CALIBRATION) {
    estCalibre = true;
    Serial.println("Calibration reussie !");
    for (int i = 0; i < NB_IR; i++) {
      Serial.print("IR"); Serial.print(i);
      Serial.print(" MIN: "); Serial.print(valeursMin[i]);
      Serial.print(" MAX: "); Serial.println(valeursMax[i]);
    }
    changerEtat(ATTENTE);
    return;
  }
  if (ct - debutEtat >= TEMPS_MAX_CALIBRATION_MS) {
    Serial.println("ERREUR : calibration echouee (rotation trop longue)");
    changerEtat(ATTENTE);
    return;
  }
  pivoterSurPlace();
}

// ---- 40 : Suivi de ligne ----
void etatSuiviLigne(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; commencerSuivi(); }

  // Diagnostic : distance vue par l'ultrason toutes les 500 ms
  static unsigned long dernierAffichage = 0;
  if (ct - dernierAffichage >= 500) {
    dernierAffichage = ct;
    Serial.print("distance = "); Serial.print(distanceCm);
    Serial.print(" cm, ligne = "); Serial.println(ligneDetectee ? "oui" : "non");
  }

  ResultatSuivi r = suivreLigne(SUIVI_VITESSE_BASE);
  if (r == LIGNE_INTROUVABLE) { Serial.println("Ligne introuvable"); changerEtat(ATTENTE); return; }
  if (r == FIN_DE_LIGNE) {           // sécurité : fin de ligne sans avoir vu l'objet
    Serial.println("Fin de ligne detectee");
    changerEtat(DEMI_TOUR);
    return;
  }
  if (distanceCm <= DIST_SIGNAL_CM) {
    Serial.println("Objet detecte : mode attentif");
    changerEtat(ATTENTIF);
  }
}

// ---- 80 : Attentif  ----
void etatAttentif(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; }   

  if (distanceCm <= DIST_DEMI_TOUR_CM) {
    Serial.print("Objet trop proche ("); Serial.print(distanceCm); Serial.println(" cm) : demi-tour");
    changerEtat(DEMI_TOUR);
    return;
  }

  ResultatSuivi r = suivreLigne(VITESSE_ATTENTIF);
  if (r == LIGNE_INTROUVABLE) { Serial.println("Ligne introuvable"); changerEtat(ATTENTE); return; }
  if (r == FIN_DE_LIGNE) {
    Serial.println("Fin de ligne detectee");
    changerEtat(DEMI_TOUR);
  }
}

// ---- 70 : Demi-tour  ----
void etatDemiTour(unsigned long ct) {
  if (entreeEtat) {
    entreeEtat = false;
    configurerEncodeurs();           
    gyro.resetData();
    gyro.update();
    anglePrecedent = gyro.getAngleZ();
    angleCumule = 0;
    Serial.println("Pivot 180 demarre");
    return;                           
  }

  float angle = gyro.getAngleZ();
  if (isnan(angle) || isinf(angle)) return;
  angleCumule += ecartAngle(angle, anglePrecedent);
  anglePrecedent = angle;

  static unsigned long dernierAffichage = 0;
  if (ct - dernierAffichage >= 250) {
    dernierAffichage = ct;
    Serial.print("angle cumule = "); Serial.println(angleCumule);
  }

  if (fabs(angleCumule) >= ANGLE_DEMI_TOUR) {
    Serial.println("Pivot 180 termine");
    changerEtat(SUIVI_LIGNE);          
    return;
  }
  if (ct - debutEtat >= TEMPS_MAX_PIVOT_MS) {
    Serial.println("ERREUR : demi-tour trop long");
    changerEtat(ATTENTE);
    return;
  }
  pivoterSurPlace();
}

// ===================== SUIVI DE LIGNE  =====================
void commencerSuivi() {
  integrale = 0; erreurPrecedente = 0; dernierPID = millis();
  positionLigne = 0; correctionPID = 0;
  positionFiltree = 0; deriveeFiltree = 0;
  premiereLecture = true; ligneDetectee = false;

  debutPerteLigne = 0;
  ligneDejaVue = false;
  dernierePosition = 0;
  derniereCorrectionValide = 0;
}

ResultatSuivi suivreLigne(int vitesseBase) {
  static unsigned long dernierCalcul = 0;
  if (millis() - dernierCalcul < PERIODE_PID_MS) return EN_COURS;
  dernierCalcul = millis();

  actualiserLigne();

  if (!ligneDetectee) {
    if (debutPerteLigne == 0) {
      debutPerteLigne = millis();
      dernierePosition = positionLigne;
    }
    unsigned long dureePerte = millis() - debutPerteLigne;

    if (!ligneDejaVue) {
      if (dureePerte >= SUIVI_RECHERCHE_MS) return LIGNE_INTROUVABLE;
      commanderMoteurs(SUIVI_VITESSE_RECHERCHE, SUIVI_VITESSE_RECHERCHE);
      return EN_COURS;
    }
   
    if (fabs(dernierePosition) > SUIVI_SEUIL_COTE && dureePerte < SUIVI_PERTE_COTE_MS) {
      float aide = (derniereCorrectionValide >= 0) ? SUIVI_CORRECTION_MAX : -SUIVI_CORRECTION_MAX;
      commanderMoteurs(constrain((int)(SUIVI_VITESSE_RECHERCHE + aide), 0, 90),
                       constrain((int)(SUIVI_VITESSE_RECHERCHE - aide), 0, 90));
      return EN_COURS;
    }
   
    if (fabs(dernierePosition) <= SUIVI_SEUIL_COTE && dureePerte < SUIVI_CONFIRM_FIN_MS) {
      commanderMoteurs(vitesseBase, vitesseBase);
      return EN_COURS;
    }
    arreterMoteurs();
    return FIN_DE_LIGNE;
  }

  debutPerteLigne = 0;
  ligneDejaVue = true;

  float correction = constrain(-correctionPID, -SUIVI_CORRECTION_MAX, SUIVI_CORRECTION_MAX);
  derniereCorrectionValide = correction;

  commanderMoteurs(constrain((int)(vitesseBase + correction), 0, SUIVI_VITESSE_MAX),
                   constrain((int)(vitesseBase - correction), 0, SUIVI_VITESSE_MAX));
  return EN_COURS;
}

// Position de la ligne + PID 
void actualiserLigne() {
  if (!estCalibre) { correctionPID = 0; ligneDetectee = false; return; }

  lireCapteurs();
  float numerateur = 0, denominateur = 0, intensiteMax = 0;

  for (int i = 0; i < NB_IR; i++) {
    int mini = valeursMin[i], maxi = valeursMax[i];
    if (maxi - mini < 50) continue;                      

    float normalisee = constrain((valeurs[i] - mini) * 1000.0f / (maxi - mini), 0.0f, 1000.0f);
    float noir = 1000.0f - normalisee;                   
    if (noir < SEUIL_BRUIT_NOIR) noir = 0;
    if (noir > intensiteMax) intensiteMax = noir;

    float poids = noir * noir / 1000.0f;                
    numerateur   += poids * (i - 2) * 1000.0f;
    denominateur += poids;
  }

  if (intensiteMax < SEUIL_INTENSITE_LIGNE || denominateur < SEUIL_POIDS_LIGNE) {
    ligneDetectee = false;
    correctionPID = 0; integrale = 0; deriveeFiltree = 0;
    premiereLecture = true;
    dernierPID = millis();
    return;
  }
  ligneDetectee = true;

  float positionBrute = numerateur / denominateur;        
  positionFiltree = premiereLecture ? positionBrute
                                    : 0.95f * positionBrute + 0.05f * positionFiltree;
  positionLigne = positionFiltree;

  unsigned long maintenant = millis();
  float dt = (maintenant - dernierPID) / 1000.0f;
  if (dt <= 0.0f) return;

  float erreur = positionLigne;
  integrale = constrain(integrale + erreur * dt, -1000.0f, 1000.0f);
  float derivee = premiereLecture ? 0 : (erreur - erreurPrecedente) / dt;
  deriveeFiltree = 0.3f * derivee + 0.7f * deriveeFiltree;

  correctionPID = constrain(KP_LIGNE * erreur + KI_LIGNE * integrale + KD_LIGNE * deriveeFiltree,
                            -50.0f, 50.0f);
  erreurPrecedente = erreur;
  dernierPID = maintenant;
  premiereLecture = false;
}

void lireCapteurs() {
  if (!lyneConnecte) return;
  for (int i = 0; i < NB_IR; i++) valeurs[i] = ss.analogRead(i);
}

// ===================== ULTRASON (labo 03) =====================
void distanceTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  if (ct - lastTime < PERIODE_ULTRASON_MS) return;
  lastTime = ct;
  float d = ultrason.distanceCm();
  distanceCm = (d <= 0 || d >= 400) ? 400 : d;           
}

// ===================== MOTEURS =====================
void configurerEncodeurs() {
  attachInterrupt(encoderRight.getIntNum(), isrEncodeurDroit, RISING);
  attachInterrupt(encoderLeft.getIntNum(), isrEncodeurGauche, RISING);
  encoderRight.setPulse(PULSE);  encoderLeft.setPulse(PULSE);
  encoderRight.setRatio(RATIO);  encoderLeft.setRatio(RATIO);

  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}

void isrEncodeurDroit() {
  if (digitalRead(encoderRight.getPortB()) == 0) encoderRight.pulsePosMinus();
  else encoderRight.pulsePosPlus();
}
void isrEncodeurGauche() {
  if (digitalRead(encoderLeft.getPortB()) == 0) encoderLeft.pulsePosMinus();
  else encoderLeft.pulsePosPlus();
}

// Gauche = -PWM, droite = +PWM pour avancer 
void commanderMoteurs(int vitesseGauche, int vitesseDroite) {
  encoderLeft.setMotorPwm(-constrain(vitesseGauche, 0, 100));
  encoderRight.setMotorPwm(constrain(vitesseDroite, 0, 100));
}

void arreterMoteurs() {
  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);
}

// Même signe sur les deux moteurs = rotation sur place 
void pivoterSurPlace() {
  encoderLeft.setMotorPwm(-VITESSE_PIVOT);
  encoderRight.setMotorPwm(-VITESSE_PIVOT);
}

float ecartAngle(float a, float b) {
  float e = a - b;
  while (e > 180.0f)  e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  return e;
}

// ===================== COMMANDES  =====================
void lireCommandes() {
  static uint8_t tamponUSB[48];
  static uint8_t longueurUSB = 0;
  static unsigned long dernierUSB = 0;
  lirePort(Serial, tamponUSB, longueurUSB, dernierUSB);
#if BLE_SUR_SERIAL2
  static uint8_t tamponBLE[48];
  static uint8_t longueurBLE = 0;
  static unsigned long dernierBLE = 0;
  lirePort(Serial2, tamponBLE, longueurBLE, dernierBLE);
#endif
}

// Lit octet par octet 
void lirePort(Stream &port, uint8_t *tampon, uint8_t &longueur, unsigned long &dernierOctet) {
  if (longueur && millis() - dernierOctet > 1000UL) longueur = 0;
  while (port.available() > 0) {
    uint8_t octet = (uint8_t)port.read();
    dernierOctet = millis();
    if (octet == '\r' || octet == '\n') {
      if (!longueur) continue;
      uint8_t debut = 0, fin = longueur;
      if (longueur >= 4 && tampon[0] == 0xFF && tampon[1] == 0x55) {
        uint8_t crc = 0;
        for (uint8_t i = 0; i < longueur - 1; ++i) crc ^= tampon[i];
        if (crc != tampon[longueur - 1]) {
          Serial.println("Trame ignoree : CRC incorrect");
          longueur = 0;
          continue;
        }
        debut = 2;
        fin = longueur - 1;
      }
      String commande;
      for (uint8_t i = debut; i < fin; ++i) commande += (char)tampon[i];
      longueur = 0;
      commande.trim();
      if (commande.length()) traiterCommande(commande);
    } else if (longueur < 48) {
      tampon[longueur++] = octet;
    } else {
      longueur = 0;
      Serial.println("Commande trop longue");
    }
  }
}

void traiterCommande(String commande) {
  String c = commande;
  c.toLowerCase();                       // accepte "GO", "go", "W", "w"...

  if      (c == "w" || c == "a" || c == "s" || c == "d" || c == "t") cmdDeplacement(commande);
  else if (c == "e")           cmdKlaxon(commande);
  else if (c.startsWith("l,")) cmdLumiere(commande);
  else if (c.startsWith("p,")) cmdVitesse(commande);
  else if (c == "c")           cmdCalibration(commande);
  else if (c == "go")          cmdGo(commande);
  else if (c == "stop")        cmdStop(commande);
  else if (c == "man")         cmdManuel(commande);
  else { Serial.print("cmd INCONNUE : "); Serial.println(commande); }
}

void repondre(String commande) {
  Serial.print("j'ai exécuté ");
  Serial.println(commande);
}

void cmdDeplacement(String commande) { repondre(commande); }   
void cmdKlaxon(String commande)      { repondre(commande); }   
void cmdLumiere(String commande)     { repondre(commande); }   
void cmdVitesse(String commande)     { repondre(commande); }   
void cmdManuel(String commande)      { repondre(commande); }   

// Fonctions actives 
void cmdCalibration(String commande) {
  repondre(commande);
  changerEtat(CALIBRATION);
}
void cmdGo(String commande) {
  repondre(commande);
  if (!estCalibre) { Serial.println("Calibration requise : envoyez C"); return; }
  changerEtat(SUIVI_LIGNE);
}
void cmdStop(String commande) {
  repondre(commande);
  changerEtat(ATTENTE);
}