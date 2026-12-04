
#include <MeAuriga.h>
#include <Wire.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>           

// ===================== CONFIGURATION  =====================
#define BAUD_RATE 115200
#define BLE_SUR_SERIAL2 0         
#define BLE_BAUD_RATE 115200

#define PULSE 9
#define RATIO 39.267
#define NB_IR 5

const bool DEBUG = true;          

// Suivi de ligne (labo 04)
const unsigned long PERIODE_PID_MS       = 10;
const int   SUIVI_VITESSE_BASE           = 95;     
const float SUIVI_CORRECTION_MAX         = 40.0f;  
const int   SUIVI_VITESSE_MAX            = 135;    
const int   SUIVI_VITESSE_RECHERCHE      = 30;
const float SUIVI_SEUIL_COTE             = 1200.0f;
const unsigned long SUIVI_CONFIRM_FIN_MS = 120;
const unsigned long SUIVI_PERTE_COTE_MS  = 1500;
const unsigned long SUIVI_RECHERCHE_MS   = 3000;

// Détection de la ligne (labo 04)
const float SEUIL_BRUIT_NOIR      = 100.0f;
const float SEUIL_INTENSITE_LIGNE = 150.0f;
const float SEUIL_POIDS_LIGNE     = 20.0f;
const float KP_LIGNE = 0.026f, KI_LIGNE = 0.0f, KD_LIGNE = 0.00012f;

// Objet de signalisation
const int   VITESSE_ATTENTIF = 60;         
const float DIST_SIGNAL_CM   = 60.0f;       
const float DIST_DEMI_TOUR_CM = 12.0f;      
const unsigned long PERIODE_ULTRASON_MS = 50;

// Embranchement en T 
const bool  DROITE_EN_PREMIER = true;       
const float SEUIL_T = 600.0f;               
const unsigned long CENTRAGE_MS = 300;  
const unsigned long FENETRE_T_MS = 250;    
const float DIST_BLOQUE_CM = 30.0f;         
const unsigned long MESURE_ATTENTE_MS = 150;   
const unsigned long MESURE_DUREE_MS   = 400;   
const unsigned long IGNORER_APRES_T_MS = 1000; 

// Pivots 
const int   VITESSE_PIVOT = 60;
const int   VITESSE_PIVOT_LENT = 50;
const float POSITION_CENTRE = 500.0f;       
const float ANGLE_CALIBRATION = 360.0f;
const float ANGLE_DEMI_TOUR   = 180.0f;
const unsigned long TEMPS_MAX_CALIBRATION_MS = 10000;
const unsigned long TEMPS_MAX_PIVOT_MS       = 8000;

// Télémétrie (suivi 2)
const unsigned long PERIODE_TELEMETRIE_MS = 1000;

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
enum ResultatPivot { PIVOT_EN_COURS, PIVOT_SUR_LIGNE, PIVOT_SANS_LIGNE, PIVOT_TROP_LONG };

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
int sousEtat = 0;

float distanceCm = 400;

// Capteur de ligne et calibration
bool lyneConnecte = false;
bool estCalibre = false;
int valeurs[NB_IR], valeursMin[NB_IR], valeursMax[NB_IR];
float noirCapteur[NB_IR];         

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
unsigned long debutPivot = 0;
bool premierCyclePivot = true;

// PWM envoyée aux roues 
int pwmGauche = 0, pwmDroite = 0;

// Chronomètre et checkpoints
bool chronoActif = false;
unsigned long chronoDebut = 0;
long chronoFinal = 0;
int cp = 0;                       
int nbT = 0;                     
unsigned long ignorerJusqua = 0;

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
  for (int i = 0; i < NB_IR; i++) {
    valeurs[i] = 0; valeursMin[i] = 1023; valeursMax[i] = 0; noirCapteur[i] = 0;
  }

  changerEtat(ATTENTE);
}

void loop() {
  currentTime = millis();
  gyro.update();
  lireCommandes();
  distanceTask(currentTime);
  machineEtat(currentTime);
  telemetrieTask(currentTime);
}

// ===================== MACHINE À ÉTATS =====================
void changerEtat(Etat e) {
  arreterMoteurs();
  etat = e;
  entreeEtat = true;
  sousEtat = 0;
  debutEtat = currentTime;         
  envoyerTelemetrie(false, true, 0);   
}

void machineEtat(unsigned long ct) {
  switch (etat) {
    case ATTENTE:       etatAttente(ct);       break;
    case CALIBRATION:   etatCalibration(ct);   break;
    case SUIVI_LIGNE:   etatSuiviLigne(ct);    break;
    case ATTENTIF:      etatAttentif(ct);      break;
    case DEMI_TOUR:     etatDemiTour(ct);      break;
    case VERIFICATION:  etatVerification(ct);  break;
    case STATIONNEMENT: etatStationnement(ct); break;
    case TERMINE:       etatTermine(ct);       break;
    default:            arreterMoteurs();      break;   
  }
}

// ---- 0 : Attente ----
void etatAttente(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; arreterMoteurs(); }
}

// ---- 10 : Calibration ----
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
    if (DEBUG) Serial.println("Debut calibration");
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
  pivoterDroite(VITESSE_PIVOT);
}

// ---- 40 : Suivi de ligne ----
void etatSuiviLigne(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; commencerSuivi(); }

  afficherDiagnostic(ct);

  ResultatSuivi r = suivreLigne(SUIVI_VITESSE_BASE);
  if (r == LIGNE_INTROUVABLE) { Serial.println("Ligne introuvable"); changerEtat(ATTENTE); return; }
  if (r == FIN_DE_LIGNE) {          
    if (DEBUG) Serial.println("Fin de ligne detectee");
    changerEtat(DEMI_TOUR);
    return;
  }

  if (ct < ignorerJusqua) return;   

  // Objet de signalisation, ou T vu directement 
  if (distanceCm <= DIST_SIGNAL_CM || estUnT()) {
    if (DEBUG) Serial.println("Signalisation : mode attentif");
    changerEtat(ATTENTIF);
  }
}

// ---- 80 : Attentif  ----
void etatAttentif(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; }   

  afficherDiagnostic(ct);

  // Sous-état 1 : T détecté
  if (sousEtat == 1) {
    commanderMoteurs(VITESSE_ATTENTIF, VITESSE_ATTENTIF);
    if (ct - debutEtat >= CENTRAGE_MS) changerEtat(VERIFICATION);
    return;
  }

  // Sécurité : objet collé au bout de la ligne
  if (distanceCm <= DIST_DEMI_TOUR_CM) {
    if (DEBUG) { Serial.print("Objet trop proche : "); Serial.println(distanceCm); }
    changerEtat(DEMI_TOUR);
    return;
  }

  ResultatSuivi r = suivreLigne(VITESSE_ATTENTIF);
  if (r == LIGNE_INTROUVABLE) { Serial.println("Ligne introuvable"); changerEtat(ATTENTE); return; }
  if (r == FIN_DE_LIGNE) {
    if (DEBUG) Serial.println("Fin de ligne detectee");
    changerEtat(DEMI_TOUR);
    return;
  }

  if (estUnTAttentif(ct)) {
    if (DEBUG) Serial.println("T detecte");
    sousEtat = 1;
    debutEtat = ct;
  }
}

// ---- 70 : Demi-tour (bout de ligne) ----
void etatDemiTour(unsigned long ct) {
  if (entreeEtat) {
    entreeEtat = false;
    configurerEncodeurs();         
    commencerPivot(ct);
    if (DEBUG) Serial.println("Pivot 180 demarre");
    return;
  }

  ResultatPivot r = pivoterVersLigne(true, ANGLE_DEMI_TOUR - 30, 330, ct);
  if (r == PIVOT_EN_COURS) return;
  if (r == PIVOT_TROP_LONG) { Serial.println("ERREUR : demi-tour trop long"); changerEtat(ATTENTE); return; }
  changerEtat(SUIVI_LIGNE);
}

// ---- 90 : Vérification (regarder d'un côté, puis de l'autre) ----
//  0 : pivot de 90° vers le premier côté (droite)
//  1 : mesure
//  2 : pivot de 180° vers l'autre côté (gauche)
//  3 : mesure
void etatVerification(unsigned long ct) {
  static float distanceMin = 400;

  if (entreeEtat) {
    entreeEtat = false;
    commencerPivot(ct);
    if (DEBUG) Serial.println(DROITE_EN_PREMIER ? "Regarde a droite" : "Regarde a gauche");
  }

  ResultatPivot r;
  switch (sousEtat) {
    case 0:   
      r = pivoterVersLigne(DROITE_EN_PREMIER, 60, 130, ct);
      if (r == PIVOT_EN_COURS) return;
      if (r == PIVOT_TROP_LONG) { Serial.println("ERREUR : pivot trop long"); changerEtat(ATTENTE); return; }
      commencerMesure(ct, distanceMin);
      sousEtat = 1;
      break;

    case 1:
      if (!mesurerCote(ct, distanceMin)) return;
      if (distanceMin > DIST_BLOQUE_CM) { cheminLibre(); return; }
      if (DEBUG) { Serial.print("Bloque a "); Serial.print(distanceMin); Serial.println(" cm"); }
      commencerPivot(ct);
      sousEtat = 2;
      break;

    case 2:   
      r = pivoterVersLigne(!DROITE_EN_PREMIER, 150, 220, ct);
      if (r == PIVOT_EN_COURS) return;
      if (r == PIVOT_TROP_LONG) { Serial.println("ERREUR : pivot trop long"); changerEtat(ATTENTE); return; }
      commencerMesure(ct, distanceMin);
      sousEtat = 3;
      break;

    case 3:
      if (!mesurerCote(ct, distanceMin)) return;
      if (distanceMin > DIST_BLOQUE_CM) { cheminLibre(); return; }
      if (DEBUG) Serial.println("T sans issue");
      changerEtat(STATIONNEMENT);
      break;
  }
}

void commencerMesure(unsigned long ct, float &distanceMin) {
  arreterMoteurs();
  debutEtat = ct;
  distanceMin = 400;
}

bool mesurerCote(unsigned long ct, float &distanceMin) {
  unsigned long t = ct - debutEtat;
  if (t < MESURE_ATTENTE_MS) return false;          
  if (distanceCm < distanceMin) distanceMin = distanceCm;
  return t >= MESURE_ATTENTE_MS + MESURE_DUREE_MS;
}

void cheminLibre() {
  if (DEBUG) Serial.println("Chemin libre");
  checkpoint(3 + nbT);              
  nbT++;
  ignorerJusqua = currentTime + IGNORER_APRES_T_MS;
  changerEtat(SUIVI_LIGNE);      
}

// ---- 100 : Stationnement (T sans issue)  ----
void etatStationnement(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; arreterMoteurs(); }
}

// ---- 120 : Terminé (STOP) ----
void etatTermine(unsigned long ct) {
  if (entreeEtat) { entreeEtat = false; arreterMoteurs(); }
}

// ===================== DÉTECTION DU T =====================
bool estUnT() {
  return ligneDetectee && noirCapteur[0] > SEUIL_T && noirCapteur[NB_IR - 1] > SEUIL_T;
}

// Mode attentif : les deux capteurs extérieurs 
bool estUnTAttentif(unsigned long ct) {
  static unsigned long noirGauche = 0, noirDroite = 0;
  if (!ligneDetectee) return false;

  if (noirCapteur[0] > SEUIL_T)         noirGauche = ct;
  if (noirCapteur[NB_IR - 1] > SEUIL_T) noirDroite = ct;
  if (noirGauche == 0 || noirDroite == 0) return false;

  unsigned long ecart = (noirGauche > noirDroite) ? noirGauche - noirDroite
                                                  : noirDroite - noirGauche;
  bool recent = (ct - noirGauche < FENETRE_T_MS) && (ct - noirDroite < FENETRE_T_MS);
  if (recent && ecart < FENETRE_T_MS) {
    noirGauche = 0;              
    noirDroite = 0;
    return true;
  }
  return false;
}

// ===================== PIVOTS AU GYRO =====================
void commencerPivot(unsigned long ct) {
  gyro.resetData();
  gyro.update();
  anglePrecedent = gyro.getAngleZ();
  angleCumule = 0;
  debutPivot = ct;
  premierCyclePivot = true;         
}

ResultatPivot pivoterVersLigne(bool droite, float angleMin, float angleMax, unsigned long ct) {
  if (premierCyclePivot) { premierCyclePivot = false; return PIVOT_EN_COURS; }

  if (ct - debutPivot >= TEMPS_MAX_PIVOT_MS) { arreterMoteurs(); return PIVOT_TROP_LONG; }

  float angle = gyro.getAngleZ();
  if (isnan(angle) || isinf(angle)) return PIVOT_EN_COURS;
  angleCumule += ecartAngle(angle, anglePrecedent);
  anglePrecedent = angle;
  float tourne = fabs(angleCumule);

  if (tourne < angleMin) {
    pivoter(droite, VITESSE_PIVOT);
    return PIVOT_EN_COURS;
  }

  actualiserLigne();
  if (ligneDetectee && fabs(positionLigne) < POSITION_CENTRE) {
    arreterMoteurs();
    if (DEBUG) { Serial.print("Pivot termine sur la ligne a "); Serial.println(tourne); }
    return PIVOT_SUR_LIGNE;
  }

  if (tourne >= angleMax) {
    arreterMoteurs();
    if (DEBUG) Serial.println("Ligne pas trouvee pendant le pivot");
    return PIVOT_SANS_LIGNE;
  }

  pivoter(droite, VITESSE_PIVOT_LENT);
  return PIVOT_EN_COURS;
}

// ===================== SUIVI DE LIGNE =====================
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

void actualiserLigne() {
  if (!estCalibre) { correctionPID = 0; ligneDetectee = false; return; }

  lireCapteurs();
  float numerateur = 0, denominateur = 0, intensiteMax = 0;

  for (int i = 0; i < NB_IR; i++) {
    noirCapteur[i] = 0;
    int mini = valeursMin[i], maxi = valeursMax[i];
    if (maxi - mini < 50) continue;                       

    float normalisee = constrain((valeurs[i] - mini) * 1000.0f / (maxi - mini), 0.0f, 1000.0f);
    float noir = 1000.0f - normalisee;                
    if (noir < SEUIL_BRUIT_NOIR) noir = 0;
    if (noir > intensiteMax) intensiteMax = noir;
    noirCapteur[i] = noir;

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

// Valeur normalisée 0-1000 d'un capteur (pour la télémétrie)
int captNormalise(int i) {
  int plage = valeursMax[i] - valeursMin[i];
  if (plage < 50) return 0;
  float n = (valeurs[i] - valeursMin[i]) * 1000.0f / plage;
  return (int)constrain(n, 0.0f, 1000.0f);
}

// ===================== ULTRASON =====================
void distanceTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  if (ct - lastTime < PERIODE_ULTRASON_MS) return;
  lastTime = ct;
  float d = ultrason.distanceCm();
  distanceCm = (d <= 0 || d >= 400) ? 400 : d;            
}

void afficherDiagnostic(unsigned long ct) {
  if (!DEBUG) return;
  static unsigned long lastTime = 0;
  if (ct - lastTime < 500) return;
  lastTime = ct;
  Serial.print("distance = "); Serial.print(distanceCm);
  Serial.print(" cm, ligne = "); Serial.println(ligneDetectee ? "oui" : "non");
}

// ===================== TÉLÉMÉTRIE JSON (ArduinoJson 6) =====================
long chrono() {
  if (chronoActif) return (long)(currentTime - chronoDebut);
  return chronoFinal;
}

// parSeconde : gz, pwm, capt     avecEtat : etat     numCp > 0 : cp
void envoyerTelemetrie(bool parSeconde, bool avecEtat, int numCp) {
  StaticJsonDocument<256> doc;

  doc["ts"] = millis();
  doc["chrono"] = chrono();

  if (parSeconde) {
    doc["gz"] = gyro.getAngleZ();

    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = pwmGauche;
    pwm["r"] = pwmDroite;

    lireCapteurs();
    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_IR; i++) capt.add(captNormalise(i));
  }

  if (avecEtat) doc["etat"] = (int)etat;
  if (numCp > 0) doc["cp"] = numCp;

  serializeJson(doc, Serial);
  Serial.println();
}

void telemetrieTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  if (ct - lastTime < PERIODE_TELEMETRIE_MS) return;
  lastTime = ct;
  envoyerTelemetrie(true, false, 0);
}

void checkpoint(int numero) {
  cp = numero;
  envoyerTelemetrie(false, false, numero);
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
  pwmGauche = constrain(vitesseGauche, 0, SUIVI_VITESSE_MAX);   
  pwmDroite = constrain(vitesseDroite, 0, SUIVI_VITESSE_MAX);
  encoderLeft.setMotorPwm(-pwmGauche);
  encoderRight.setMotorPwm(pwmDroite);
}

void arreterMoteurs() {
  pwmGauche = 0; pwmDroite = 0;
  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);
}

// Vérifié sur le robot : +PWM sur les deux = rotation vers la DROITE,
//                        -PWM sur les deux = rotation vers la GAUCHE.
void pivoterDroite(int vitesse) {
  pwmGauche = vitesse; pwmDroite = -vitesse;
  encoderLeft.setMotorPwm(vitesse);
  encoderRight.setMotorPwm(vitesse);
}

void pivoterGauche(int vitesse) {
  pwmGauche = -vitesse; pwmDroite = vitesse;
  encoderLeft.setMotorPwm(-vitesse);
  encoderRight.setMotorPwm(-vitesse);
}

void pivoter(bool droite, int vitesse) {
  if (droite) pivoterDroite(vitesse);
  else        pivoterGauche(vitesse);
}

float ecartAngle(float a, float b) {
  float e = a - b;
  while (e > 180.0f)  e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  return e;
}

// ===================== COMMANDES =====================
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

// Fonctions encore vides
void cmdDeplacement(String commande) { repondre(commande); }   // W, A, S, D, T
void cmdKlaxon(String commande)      { repondre(commande); }   // E
void cmdLumiere(String commande)     { repondre(commande); }   // l,r,g,b  ou  l,i,r,g,b
void cmdVitesse(String commande)     { repondre(commande); }   // p,x
void cmdManuel(String commande)      { repondre(commande); }   // MAN

// Fonctions actives
void cmdCalibration(String commande) {
  repondre(commande);
  changerEtat(CALIBRATION);
}

void cmdGo(String commande) {
  repondre(commande);
  if (!estCalibre) { Serial.println("Calibration requise : envoyez C"); return; }
  if (etat != ATTENTE && etat != TERMINE && etat != STATIONNEMENT) return;   

  cp = 0;
  nbT = 0;
  ignorerJusqua = 0;
  chronoDebut = currentTime;         
  chronoActif = true;
  changerEtat(SUIVI_LIGNE);
}

void cmdStop(String commande) {
  repondre(commande);
  if (chronoActif) {
    chronoFinal = (long)(currentTime - chronoDebut);
    chronoActif = false;
  }
  changerEtat(TERMINE);
}