#include <MeAuriga.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

const int nombreCapteurs = 5;
const int dernierChiffreDa = 6;
const int avantDernierChiffreDa = 2;
const int nombreDel = 12;
const int brocheDel = 44;
const int brocheKlaxon = 45;

const int delDevant[6] = {1, 2, 3, 4, 5, 6};
const int delDerriere[6] = {7, 8, 9, 10, 11, 12};
MeRGBLed anneau(PORT0, nombreDel);
MeBuzzer klaxon;
int vitesseCroisierePwm = 100;
int nombreCheckpoints = 0;
bool colisRecupere = false;
bool colisDepose = false;
bool checkpointAAtteint = false;
bool pauseCheckpointATerminee = false;
bool finRubanColisEnCours = false;
unsigned long debutPauseCheckpointA = 0;
unsigned long debutFinRubanColis = 0;
bool objectifManuelAtteint = false;
bool alignementStationnement = false;
bool demandeFinMission = false;
bool demandeModeManuel = false;
bool delParcoursAActualiser = false;
bool klaxonActif = false;
unsigned long debutKlaxon = 0;
unsigned long debutSequenceDemarrage = 0;
unsigned long derniereCommandeManuelle = 0;
// Le client du professeur repete la touche maintenue a 10 Hz.
const unsigned long delaiCommandeManuelle = 1000;
enum DirectionManuelle {IMMOBILE, AVANCER, GAUCHE, RECULER, DROITE};
DirectionManuelle directionManuelle = IMMOBILE;
const int vitesseStationnement = 15;
// Avance en cm depuis le T pour entrer entre les deux lignes. A mesurer.
const float distanceEntreeStationnement = 10.0;
// Arret avant l'objet devant le casier. Garder au-dessus de 10 cm.
const int distanceArretStationnement = 12;
// Limite de securite, a verifier selon les dimensions du casier.
const float distanceMaximaleStationnement = 35.0;
const unsigned long dureeMaximaleStationnement = 15000;
const byte adresseCapteur = 0x49;
const byte adresseGyroscope = 0x69;
const int vitesseCalibration = 25;
const int vitesseFinCalibration = 15;
const int angleCalibration = 360;
const int angleRalentissementCalibration = 45;
const int contrasteMinimum = 50;
// Ecarter les valeurs faibles du fond avant de calculer la direction.
const int seuilNoir = 400;
const int seuilNoirRecherche = 600;
const int zoneCentre = 250;
const int seuilPwmArret = 120;
const unsigned long dureeMaximaleCalibration = 10000;
const unsigned long periodeLecture = 20;
const unsigned long periodeTelemetrie = 1000;
const unsigned long confirmationPerteLigne = 100;
const unsigned long dureeMaximaleRecherche = 2000;
const unsigned long dureeMaximaleDemiTour = 8000;
const unsigned long pauseDemiTour = 200;
const unsigned long tempsSansRotation = 1500;

const int vitesseLigne = 80;
const int vitesseDepartBlanc = 60;
const int vitesseRecherche = 20;
const int vitesseDemiTour = 20;
const int vitesseFinDemiTour = 15;
const int angleDemiTour = 180;
const int toleranceDemiTour = 3;
// P, D et la limite suivent la vitesse pour garder le meme rayon de virage.
const float gainProportionnelLigne = 17.8;
// Avec le pas divise par deux, I est divise par deux et D multiplie par deux.
const float gainIntegralLigne = 0.01;
const float gainDeriveLigne = 7.1;
const float limiteIntegrale = 20;
const float limiteCorrection = 36;
const unsigned long periodeCorrectionPid = 20;

MeGyro gyro(0, adresseGyroscope);
MeEncoderOnBoard encoderLeft(SLOT2);
MeEncoderOnBoard encoderRight(SLOT1);
Adafruit_seesaw capteurDeLigne;

struct Capteur { int valeurMinimale; int valeurMaximale; int valeurBruteLue; int valeurLueNormalisee; };

Capteur capteurs[nombreCapteurs];

// L'objet est a 30 cm du T : passer en attentif avant d'y arriver.
const int distanceVigilance = 40;
const int distanceArretSecurite = 10;
// Arret d'urgence pendant le parcours autonome : deux mesures de suite.
const int distanceArretUrgence = 6;
// Objet de signalisation disparu : revenir au suivi normal.
const int distanceFinVigilance = 60;
const int nombreMesuresFinVigilance = 15;
const unsigned long periodeSonar = 100;
// 6 ms couvrent environ un metre et limitent le blocage du suivi sans echo.
const unsigned long attenteEcho = 6000;
MeUltrasonicSensor sonar(PORT_10);

// Reglages du T a mesurer sur la piste.
const int seuilDetectionT = 600;
// Sur un T aborde en biais, les capteurs croisent la barre l'un apres l'autre.
const unsigned long fenetreDetectionT = 200;
const int vitesseAttentif = 40;
// Fin de ligne centree en mode attentif : la barre du T vient d'etre depassee.
const long zoneFinLigneCentree = 500;
const float distanceCentreApresBarre = 2.0;
// Avance en cm pour placer l'axe des roues au centre du T avant le pivot.
const float distanceCentreVariationEmbranchement = 4.0;
const float tourRoueCm = 20.26;
const int vitesseCentrageT = 20;
const unsigned long dureeMaximaleCentrageT = 3000;
const unsigned long dureeMaximaleMesureCote = 1500;
const int nombreMesuresCote = 3;
const int distanceCoteBloque = 30;
const int angleVirageDroite = 90;
const int angleVersGauche = -180;
enum EtapeVerification {CENTRER_T, VERIFIER_DROITE, VERIFIER_GAUCHE};
EtapeVerification etapeVerification = CENTRER_T;
int angleVirageDemande = angleVirageDroite;
bool tVerrouille = false;
int lecturesHorsT = 0;
bool noirCapteurVu[nombreCapteurs];
unsigned long dernierNoirCapteur[nombreCapteurs];
bool barreLargeVue = false;
unsigned long derniereBarreLarge = 0;
int lecturesLargesConsecutives = 0;
float distanceCentrageT = distanceCentreVariationEmbranchement;
long dernierePositionSuivie = 0;
int mesuresUrgence = 0;
bool nouvelleLectureCapteurs = false;
bool nouvelleMesureSonar = false;
bool sonarHorsPortee = false;

enum Etat {ATTENTE = 0, CALIBRATION = 10, DEMARRAGE = 20, RECHERCHE_LIGNE = 30, SUIVRE_LIGNE = 40, VIRAGE = 50, APPROCHE_COLIS = 60, DEMI_TOUR = 70, ATTENTIF = 80, VERIFICATION = 90, STATIONNEMENT = 100, MANUEL = 110, TERMINE = 120};
Etat appState = ATTENTE;
bool demandeCalibration = false;
bool demandeSuivi = false;
bool demandeArret = false;
bool capteurLignePret = false;
bool gyroscopePret = false;
bool estCalibre = false;
bool lecturePrete = false;
bool lignePresente = false;
bool perteLigneEnCours = false;
bool ligneVue = false;
bool anglePerteValide = false;
bool rechercheCourbeEnCours = false;
bool sonarPret = false;
float distanceSonar = 0;
long positionLigne = 0;
int dernierCoteLigne = 0;
unsigned long currentTime = 0;
unsigned long debutCalibration = 0;
unsigned long derniereLecture = 0;
unsigned long derniereCorrection = 0;
unsigned long debutPerteLigne = 0;
unsigned long debutRechercheCourbe = 0;
float anglePrecedent = 0;
float angleParcouru = 0;
float integraleLigne = 0;
float erreurPrecedenteLigne = 0;
float correctionLigne = 0;
float angleDerniereLecture = 0;
float angleDepuisPerte = 0;

  bool missionEnCours = false;
  bool chronometreEnCours = false;
unsigned long debutChronometre = 0;
  unsigned long chronometreArrete = 0;
int prochainCheckpointT = 3;
int checkpointAEnvoyer = 0;
    enum PhaseParcours {DEPART_SUR_BLANC, ALLER_VERS_COLIS, RETOUR_DU_COLIS, EMBRANCHEMENTS};
PhaseParcours phaseParcours = EMBRANCHEMENTS;
// Negatif : a gauche. Positif : a droite. Mettre 90 si le trace est en miroir.
const int anglePremierVirage = -90;
const int distanceDetectionColis = 50;
const int distanceArretColis = 20;
  const int vitesseApprocheColis = 20;
const int vitesseFinApprocheColis = 18;
const unsigned long dureeMaximaleRechercheLigne = 15000;
  const unsigned long dureeMaximaleApprocheColis = 15000;
const unsigned long dureeSansEchoColis = 500;
// Pendant l'approche, chercher la boite par balayage avant d'abandonner.
const unsigned long dureeRepriseEchoColis = 5000;
const unsigned long attenteAvantBalayageColis = 300;
// Pivot maximal de chaque cote du cap d'approche. A ajuster sur la piste.
const int angleBalayageColis = 20;
const int vitesseBalayageColis = 15;
// Au-dela, l'echo vient d'autre chose que la boite.
const int distanceMaximaleBoite = 60;
const float gainCorrectionCap = 1.5;
const float limiteCorrectionCap = 8;

void interruptionGauche() {
  if (digitalRead(encoderLeft.getPortB()) == LOW) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}

void interruptionDroite() {
  if (digitalRead(encoderRight.getPortB()) == LOW) {

    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
  }
}

const float gainVitesseMoteur = 0.18;
const float gainVitesseDemarrage = 0.6;
const float vitesseRoueImmobile = 3;

void aiderDemarrage(MeEncoderOnBoard &moteur) {
  bool roueCommandee = moteur.getCurPwm() != 0;
  bool roueImmobile = fabs(moteur.getCurrentSpeed()) < vitesseRoueImmobile;
  if (roueCommandee && roueImmobile) {
    moteur.setSpeedPid(gainVitesseDemarrage, 0, 0);
  }
  else {
    moteur.setSpeedPid(gainVitesseMoteur, 0, 0);
  }
}

void configurerEncodeurs() {
  attachInterrupt(encoderLeft.getIntNum(), interruptionGauche, RISING);
  attachInterrupt(encoderRight.getIntNum(), interruptionDroite, RISING);
  encoderLeft.setPulse(9);
  encoderRight.setPulse(9);
  encoderLeft.setRatio(39.267);
  encoderRight.setRatio(39.267);
  encoderLeft.setSpeedPid(gainVitesseMoteur, 0, 0);
  encoderRight.setSpeedPid(gainVitesseMoteur, 0, 0);
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}

void arreterMoteurs() {
  encoderLeft.setTarPWM(0);
  encoderRight.setTarPWM(0);
  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);
  integraleLigne = 0;
  erreurPrecedenteLigne = 0;
  correctionLigne = 0;
  perteLigneEnCours = false;
}

unsigned long calculerChronometre(unsigned long temps) {
  if (chronometreEnCours) {
    return temps - debutChronometre;
  }
  return chronometreArrete;
}

void arreterChronometre() {
  chronometreArrete = calculerChronometre(millis());
  chronometreEnCours = false;
  missionEnCours = false;
}

void enregistrerCheckpoint(int numeroCheckpoint) {
  checkpointAEnvoyer = numeroCheckpoint;
  nombreCheckpoints = constrain(numeroCheckpoint, 0, 6);
  delParcoursAActualiser = true;
}

void enregistrerCheckpointT() {
  // Les T donnent C (3) et D (4). E (5) est reserve au stationnement.
  if (prochainCheckpointT > 4) {
    return;
  }
  enregistrerCheckpoint(prochainCheckpointT);
  prochainCheckpointT++;
}

void changerEtat(Etat prochainEtat) {
  arreterMoteurs();
  directionManuelle = IMMOBILE;
  if (prochainEtat == ATTENTE && demandeFinMission) {
    prochainEtat = TERMINE;
  } else if (prochainEtat == ATTENTE && demandeModeManuel) {
    prochainEtat = MANUEL;
  }
  if (prochainEtat == ATTENTE || prochainEtat == TERMINE) {
    arreterChronometre();
  }
  appState = prochainEtat;
  demandeFinMission = false;
  demandeModeManuel = false;
  demandeCalibration = false;
  demandeSuivi = false;
  demandeArret = false;
}

void demanderArret(const char* raison) {

  demandeFinMission = false;
  demandeModeManuel = false;
  directionManuelle = IMMOBILE;
  arreterMoteurs();
  demandeArret = true;
  demandeCalibration = false;
  demandeSuivi = false;
  Serial.print("Arret : ");
  Serial.println(raison);
}

void interrompreCalibration(const char* raison) {
  estCalibre = false;
  lecturePrete = false;
  lignePresente = false;
  demanderArret(raison);
}

void confirmerCommande(const char* commande) {
  Serial.print("j'ai execute ");
  Serial.println(commande);
}

// Les commandes demandent une action. L'etat MANUEL commande les moteurs.
void choisirDirectionManuelle(DirectionManuelle direction) {
  if (appState != MANUEL || demandeArret) {
    Serial.println("Mouvement refuse : entrer en MAN");
    return;
  }

    directionManuelle = direction;
  derniereCommandeManuelle = millis();
}

void commandeAvancer() {
  confirmerCommande("W");
  choisirDirectionManuelle(AVANCER);
}
void commandeGauche() {
  confirmerCommande("A");
  choisirDirectionManuelle(GAUCHE);
}
void commandeReculer() {
  confirmerCommande("S");
  choisirDirectionManuelle(RECULER);
}
void commandeDroite() {
  confirmerCommande("D");
  choisirDirectionManuelle(DROITE);
}
void commandeKlaxon() {
  confirmerCommande("E");
  klaxonActif = true;
  debutKlaxon = millis();
}

void commandeArreter() {
  confirmerCommande("T");
  directionManuelle = IMMOBILE;
  arreterMoteurs();
  if (appState != MANUEL) {
    demandeArret = true;
  }
}

void commandeVitesse(int vitesseDemandee) {
  vitesseCroisierePwm = vitesseDemandee;
  Serial.print("j'ai execute p,");
  Serial.println(vitesseDemandee);
}

void commandeLumiere(int rouge, int vert, int bleu) {
  anneau.setColor(rouge, vert, bleu);
  anneau.show();
  confirmerCommande("l");
}

void commandeLumiereDel(int numeroDel, int rouge, int vert, int bleu) {
  anneau.setColor(numeroDel, rouge, vert, bleu);
  anneau.show();
  confirmerCommande("l,i");
}

void commandeCalibration() {
  confirmerCommande("C");
  if (demandeArret || (appState != ATTENTE && appState != TERMINE)) {
    Serial.println("Envoyer STOP avant une autre tache");
  } else if (!gyroscopePret || !capteurLignePret) {
    Serial.println("Capteur ou gyroscope indisponible : verifier puis Reset");
  } else {
    demandeCalibration = true;
  }
}

void commandeDemarrer() {
  confirmerCommande("GO");

   if (demandeArret || (appState != ATTENTE && appState != TERMINE)) {
    Serial.println("Envoyer STOP avant une autre tache");
  } else if (!estCalibre) {
    Serial.println("Calibration requise : envoyer C");
  } else if (!gyroscopePret || !capteurLignePret) {
    Serial.println("Capteur ou gyroscope indisponible : verifier puis Reset");
  } else {
    demandeSuivi = true;
  }

}

void commandeStop() {
  confirmerCommande("STOP");
  arreterMoteurs();
  directionManuelle = IMMOBILE;
  klaxonActif = false;
  klaxon.noTone();
  demandeArret = true;
  demandeFinMission = true;
  demandeModeManuel = false;
}

void commandeManuel() {
  confirmerCommande("MAN");
  if (demandeArret) {
    return;
  }
  arreterMoteurs();
  directionManuelle = IMMOBILE;
  demandeArret = true;
  demandeModeManuel = true;
}

bool lireParametres(const char* texte, int valeurs[], int& nombreValeurs) {
  nombreValeurs = 0;
  
  int valeurEnCours = 0;
  bool chiffrePresent = false;
  for (int indice = 0; ; indice++) {
    char caractere = texte[indice];
    if (caractere >= '0' && caractere <= '9') {
      int chiffre = caractere - '0';
      if (valeurEnCours > (255 - chiffre) / 10) {
        return false;
      }
      valeurEnCours = valeurEnCours * 10 + chiffre;
      chiffrePresent = true;
    } else if (caractere == ',' || caractere == '\0') {
      if (!chiffrePresent || nombreValeurs >= 4) {
        return false;

      }
      valeurs[nombreValeurs] = valeurEnCours;
      nombreValeurs++;
      if (caractere == '\0') {
        return true;
      }
      valeurEnCours = 0;
      chiffrePresent = false;
    } else {
      return false;
    }
  }
}

bool estMessageService(const char* commande) {
  return strcmp(commande, "+ERROR:2") == 0 || strcmp(commande, "+READY") == 0;
}

void traiterCommande(const char* commande) {
  if (estMessageService(commande)) {
    return;
  }
  if (strcmp(commande, "W") == 0) {
    commandeAvancer();
  }
  else if (strcmp(commande, "A") == 0) {
    commandeGauche();
  }
  else if (strcmp(commande, "S") == 0) {
    commandeReculer();
  }
  else if (strcmp(commande, "D") == 0) {
    commandeDroite();
  }
  else if (strcmp(commande, "T") == 0) {
    commandeArreter();
  }
  else if (strcmp(commande, "E") == 0) {
    commandeKlaxon();
  }
  else if (strcmp(commande, "C") == 0) {
    commandeCalibration();
  }
  else if (strcmp(commande, "GO") == 0) {
    commandeDemarrer();
  }
  else if (strcmp(commande, "STOP") == 0) {
    commandeStop();
  }
  else if (strcmp(commande, "MAN") == 0) {
    commandeManuel();
  }
  else {
    int valeurs[4];
    int nombreValeurs = 0;
    bool commandeNumerique = (commande[0] == 'p' || commande[0] == 'l') && commande[1] == ',';
    if (commandeNumerique && lireParametres(commande + 2, valeurs, nombreValeurs)) {
      if (commande[0] == 'p' && nombreValeurs == 1 && valeurs[0] >= 50) {
        commandeVitesse(valeurs[0]);
        return;
      }
      if (commande[0] == 'l' && nombreValeurs == 3) {
        commandeLumiere(valeurs[0], valeurs[1], valeurs[2]);
        return;
      }
      if (commande[0] == 'l' && nombreValeurs == 4 && valeurs[0] >= 1 && valeurs[0] <= 12) {
        commandeLumiereDel(valeurs[0], valeurs[1], valeurs[2], valeurs[3]);
        return;
      }
    }
    // Une commande inconnue est ignoree : la mission continue.
    Serial.print("cmd INCONNUE : ");
    Serial.println(commande);
  }
}

void commandeTask() {
  static char commande[32];
  static byte longueur = 0;
  static byte enteteBluetooth = 0;
  static bool invalide = false;
  static bool tropLongue = false;

  static bool expiree = false;
  static int octetInvalide = -1;
  static unsigned long dernierCaractere = 0;
  unsigned long temps = millis();

  if ((longueur > 0 || invalide || enteteBluetooth != 0) && !expiree && temps - dernierCaractere >= 1000) {
    commande[longueur] = '\0';
    if (!invalide && estMessageService(commande)) {
      traiterCommande(commande);
      longueur = 0;
      enteteBluetooth = 0;

    } else {
      Serial.println("cmd INCONNUE : message incomplet");
      invalide = true;
      expiree = true;
    }
  }

  for (int i = 0; i < 32 && Serial.available() > 0; i++) {
    byte caractere = Serial.read();
    dernierCaractere = temps;

    // Retirer FF 55 seulement s'il est present au debut.
    if (longueur == 0 && !invalide) {
      if (enteteBluetooth == 0 && caractere == 0xFF) {
        enteteBluetooth = 1;

        continue;
      }
      if (enteteBluetooth == 1) {
        enteteBluetooth = 2;
        if (caractere == 0x55) {
          continue;
        }
        invalide = true;
        octetInvalide = 0xFF;
      }
    }

    if (caractere == '\n' || caractere == '\r') {
      commande[longueur] = '\0';
      byte debut = 0; 

        while (debut < longueur && (commande[debut] == ' ' || commande[debut] == '\t')) {
          debut++;
        }
      while (longueur > debut && (commande[longueur - 1] == ' ' || commande[longueur - 1] == '\t')) {
        commande[--longueur] = '\0';
      }

      if (invalide && !expiree) {
        if (tropLongue) {
          Serial.println("cmd INCONNUE : message trop long");
        } else {
          Serial.print("cmd INCONNUE : octet invalide ");
          Serial.println(octetInvalide);
        }
      } else if (!invalide && longueur > debut) {
        traiterCommande(commande + debut);
      }
      longueur = 0;
      enteteBluetooth = 0;
      invalide = false;
      tropLongue = false;
      expiree = false;
      octetInvalide = -1;
    } else if (!invalide) {
      if ((caractere >= 32 && caractere <= 126) || caractere == '\t') {
        if (longueur < sizeof(commande) - 1) {
          commande[longueur++] = caractere;
        } else {
          invalide = true;
          tropLongue = true;
        }
      } else {
        invalide = true;
        octetInvalide = caractere;
      }
    }
  }
}

bool lireCapteurs() {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(adresseCapteur);
    if (!capteurLignePret || Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) {
      return false;
    }
  for (int i = 0; i < nombreCapteurs; i++) {
    unsigned int valeurCapteurLue = capteurDeLigne.analogRead(i);
    if (valeurCapteurLue > 1023 || Wire.getWireTimeoutFlag()) {
      return false;
    }
    capteurs[i].valeurBruteLue = valeurCapteurLue;
    // Les min/max restent fixes apres la calibration.
    if (appState == CALIBRATION) {
      if (capteurs[i].valeurBruteLue < capteurs[i].valeurMinimale) {
        capteurs[i].valeurMinimale = capteurs[i].valeurBruteLue;
      }
      if (capteurs[i].valeurBruteLue > capteurs[i].valeurMaximale) {
        capteurs[i].valeurMaximale = capteurs[i].valeurBruteLue;
      }
    }
  }
  return true;
}

bool calibrationValide() {
  for (int i = 0; i < nombreCapteurs; i++) {
    if (capteurs[i].valeurMaximale - capteurs[i].valeurMinimale < contrasteMinimum) {
      return false;
    }
  }
  return true;
}

bool calculerPosition() {
  long sommePositionsPonderees = 0;
  long sommeIntensitesCapteurs = 0;
  lignePresente = false;
  positionLigne = 0;
  for (int i = 0; i < nombreCapteurs; i++) {
    int plageValeursCapteur = capteurs[i].valeurMaximale - capteurs[i].valeurMinimale;
    if (plageValeursCapteur < contrasteMinimum) {
      return false;
    }
    long intensiteLigneNoire = (capteurs[i].valeurMaximale - capteurs[i].valeurBruteLue) * 1000L / plageValeursCapteur;
    intensiteLigneNoire = constrain(intensiteLigneNoire, 0L, 1000L);
    capteurs[i].valeurLueNormalisee = intensiteLigneNoire;
    if (intensiteLigneNoire >= seuilNoir) {
      lignePresente = true;
      sommePositionsPonderees += intensiteLigneNoire * (i - 2);
      sommeIntensitesCapteurs += intensiteLigneNoire;
    }
  }
  if (lignePresente && sommeIntensitesCapteurs > 0) {
    positionLigne = sommePositionsPonderees * 1000L / sommeIntensitesCapteurs;
  }
  return true;
}

bool ligneNoireFrancheDetectee() {
  for (int indiceCapteur = 0; indiceCapteur < nombreCapteurs; indiceCapteur++) {
    if (capteurs[indiceCapteur].valeurLueNormalisee >= seuilNoirRecherche) {
      return true;
    }
  }
  return false;
}

bool estEmbranchementT() {
  int nombreCapteursNoirs = 0;
  for (int indiceCapteur = 0; indiceCapteur < nombreCapteurs; indiceCapteur++) {
    if (capteurs[indiceCapteur].valeurLueNormalisee >= seuilDetectionT) {
      nombreCapteursNoirs++;
    }
  }
  bool centreNoir = capteurs[2].valeurLueNormalisee >= seuilDetectionT;
  bool bordGaucheNoir = capteurs[0].valeurLueNormalisee >= seuilDetectionT;
  bool bordDroitNoir = capteurs[4].valeurLueNormalisee >= seuilDetectionT;
  // Sur un T aborde en biais, les deux bords ne voient pas le noir ensemble.
  return nombreCapteursNoirs >= 3 && centreNoir && (bordGaucheNoir || bordDroitNoir);
}

void effacerMemoireT() {
  for (int indiceCapteur = 0; indiceCapteur < nombreCapteurs; indiceCapteur++) {
    noirCapteurVu[indiceCapteur] = false;
  }
  barreLargeVue = false;
  lecturesLargesConsecutives = 0;
}

// Retenir quand chaque capteur a vu du noir franc et quand la barre etait large.
void memoriserBarreT(unsigned long temps) {
  int nombreCapteursNoirs = 0;
  for (int indiceCapteur = 0; indiceCapteur < nombreCapteurs; indiceCapteur++) {
    if (capteurs[indiceCapteur].valeurLueNormalisee >= seuilDetectionT) {
      nombreCapteursNoirs++;
      noirCapteurVu[indiceCapteur] = true;
      dernierNoirCapteur[indiceCapteur] = temps;
    }
  }
  if (nombreCapteursNoirs >= 3) {
    lecturesLargesConsecutives++;
  } else {
    lecturesLargesConsecutives = 0;
  }
  if (lecturesLargesConsecutives >= 2) {
    barreLargeVue = true;
    derniereBarreLarge = temps;
  }
}

bool capteurNoirRecent(int indiceCapteur, unsigned long temps) {
  return noirCapteurVu[indiceCapteur] && temps - dernierNoirCapteur[indiceCapteur] <= fenetreDetectionT;
}

// T : barre large sur deux lectures, puis centre et deux bords noirs dans la fenetre.
// Une courbe ou un angle droit ne noircit jamais les deux bords en si peu de temps.
bool tConfirme(unsigned long temps) {
  if (!nouvelleLectureCapteurs || tVerrouille) {
    return false;
  }
  bool barreRecente = barreLargeVue && temps - derniereBarreLarge <= fenetreDetectionT;
  return barreRecente && capteurNoirRecent(0, temps) && capteurNoirRecent(2, temps) && capteurNoirRecent(4, temps);
}

void commencerVerificationT(float distanceCentrage) {
  Serial.println("T detecte");
  effacerMemoireT();
  distanceCentrageT = distanceCentrage;
  tVerrouille = true;
  lecturesHorsT = 0;
  etapeVerification = CENTRER_T;
  changerEtat(VERIFICATION);
}

void positionTask(unsigned long temps) {
  if (!estCalibre || temps - derniereLecture < periodeLecture) {
    return;
  }
  derniereLecture = temps;
  lecturePrete = false;
  if (!lireCapteurs()) {
    interrompreCalibration("lecture LyneTracker invalide");
    return;
  }
  if (!calculerPosition()) {
    interrompreCalibration("calibration insuffisante");
    return;
  }
  lecturePrete = true;
  nouvelleLectureCapteurs = true;
  if (tVerrouille) {
    if (estEmbranchementT()) {
      lecturesHorsT = 0;
    }
    else {
      lecturesHorsT++;
    }
    if (lecturesHorsT >= 3) {
      tVerrouille = false;
    }
    effacerMemoireT();
  } else {
    memoriserBarreT(temps);
  }
}

void afficherBilan() {
  for (int i = 0; i < nombreCapteurs; i++) {
    Serial.print("IR");
    Serial.print(i);
    Serial.print(" min:");
    Serial.print(capteurs[i].valeurMinimale);
    Serial.print(" max:");
    Serial.println(capteurs[i].valeurMaximale);
  }
  Serial.print("estCalibre:");
  Serial.println(estCalibre);
}

bool suivreAnglePerte() {
  float angle = gyro.getAngleZ();
  if (!anglePerteValide || !gyroscopePret || !isfinite(angle)) {
    anglePerteValide = false;
    return false;
  }
  float variation = angle - angleDerniereLecture;
  if (variation > 180) {
    variation -= 360;
  }
  else if (variation < -180) {
    variation += 360;
  }
  if (!isfinite(variation) || fabs(variation) > 90) {
    anglePerteValide = false;
    return false;
  }
  angleDepuisPerte += variation;
  angleDerniereLecture = angle;
  return true;
}

void sonarTask(unsigned long temps) {
  static unsigned long derniereMesure = 0;
  if (temps - derniereMesure < periodeSonar) {
    return;
  }
  derniereMesure = temps;
  sonar.dWrite2(LOW);
  delayMicroseconds(2);
  sonar.dWrite2(HIGH);
  delayMicroseconds(10);
  sonar.dWrite2(LOW);
  pinMode(sonar.pin2(), INPUT);
  unsigned long dureeEcho = pulseIn(sonar.pin2(), HIGH, attenteEcho);
  nouvelleMesureSonar = true;
  sonarPret = dureeEcho > 0;
  distanceSonar = dureeEcho / 58.0;
  // Comme distanceCm() de MakeBlock, aucun echo signifie hors portee.
  sonarHorsPortee = dureeEcho == 0 || distanceSonar >= 400;
  if (distanceSonar < 2 || distanceSonar >= 400) {
    sonarPret = false;
  }
}

bool effortTropEleve() {
  return abs(encoderLeft.getCurPwm()) >= seuilPwmArret || abs(encoderRight.getCurPwm()) >= seuilPwmArret;
}

void preparerSuivi(unsigned long temps) {
  lecturePrete = false;
  perteLigneEnCours = false;
  rechercheCourbeEnCours = false;
  derniereLecture = temps - periodeLecture;
  derniereCorrection = temps - periodeCorrectionPid;
}

void avancerAvecCap(unsigned long temps, float capSouhaite, int vitesse) {
  float erreurCap = capSouhaite - gyro.getAngleZ();
  while (erreurCap > 180) {
    erreurCap -= 360;
  }
  while (erreurCap < -180) {
    erreurCap += 360;
  }
  float correctionCap = gainCorrectionCap * erreurCap;
  // A basse vitesse, garder au moins deux tiers de la consigne sur chaque roue.
  float limiteCorrectionSelonVitesse = vitesse / 3.0;
  if (limiteCorrectionSelonVitesse > limiteCorrectionCap) {
    limiteCorrectionSelonVitesse = limiteCorrectionCap;
  }
  correctionCap = constrain(correctionCap, -limiteCorrectionSelonVitesse, limiteCorrectionSelonVitesse);
  if (missionEnCours && !chronometreEnCours) {
    debutChronometre = temps;
    chronometreEnCours = true;
  }
  encoderLeft.runSpeed(vitesse + correctionCap);
  encoderRight.runSpeed(-(vitesse - correctionCap));
}

// Retourne vrai seulement pour une fin de ligne en mode attentif.
bool avancerSurLigne(unsigned long temps, bool estAttentif) {
  if (!estCalibre) {
    demanderArret("calibration requise");
    return false;
  }
  positionTask(temps);
  if (demandeArret || !lecturePrete) {
    return false;
  }
  if (effortTropEleve()) {
    demanderArret("effort eleve : verifier roues et encodeurs");
    return false;
  }
  if (!lignePresente) {
    if (!perteLigneEnCours) {
      perteLigneEnCours = true;
      debutPerteLigne = temps;
      angleDerniereLecture = gyro.getAngleZ();
      angleDepuisPerte = 0;
      anglePerteValide = gyroscopePret && isfinite(angleDerniereLecture);
    }
    if (anglePerteValide) {
      suivreAnglePerte();
    }
    if (temps - debutPerteLigne < confirmationPerteLigne) {
      return false;
    }
    // Fin de ligne centree : barre du T depassee. Sortie par un bord : courbe.
    bool finLigneCentree = dernierePositionSuivie >= -zoneFinLigneCentree && dernierePositionSuivie <= zoneFinLigneCentree;
    if (estAttentif && ligneVue && finLigneCentree && !rechercheCourbeEnCours) {
      arreterMoteurs();
      return true;
    }
    if (!ligneVue || dernierCoteLigne == 0) {
      demanderArret("ligne perdue sans objet : replacer le robot");
      return false;
    }
    if (!rechercheCourbeEnCours) {
      arreterMoteurs();
      perteLigneEnCours = true;
      rechercheCourbeEnCours = true;
      debutRechercheCourbe = temps;
      Serial.println("Recherche de la courbe");
    }
    effacerMemoireT();
    bool transitionDelai = temps - debutRechercheCourbe >= dureeMaximaleRecherche;
    bool transitionAngle = anglePerteValide && fabs(angleDepuisPerte) >= angleDemiTour - toleranceDemiTour;
    if (transitionDelai || transitionAngle) {
      demanderArret("courbe non retrouvee : verifier la piste");
      return false;
    }
    int vitessePivot = dernierCoteLigne * vitesseRecherche;
    encoderLeft.runSpeed(vitessePivot);
    encoderRight.runSpeed(vitessePivot);
    return false;
  }
  if (rechercheCourbeEnCours) {
    arreterMoteurs();
    rechercheCourbeEnCours = false;
    derniereCorrection = temps - periodeCorrectionPid;
  }

  perteLigneEnCours = false;
  ligneVue = true;
  dernierePositionSuivie = positionLigne;
  if (positionLigne < -zoneCentre) {
    dernierCoteLigne = -1;
  }
  else if (positionLigne > zoneCentre) {
    dernierCoteLigne = 1;
  }
  if (temps - derniereCorrection < periodeCorrectionPid) {
    return false;
  }
  derniereCorrection = temps;

  float erreur = positionLigne / 1000.0;
  integraleLigne = constrain(integraleLigne + erreur, -limiteIntegrale, limiteIntegrale);
  float variation = erreur - erreurPrecedenteLigne;
  correctionLigne = gainProportionnelLigne * erreur + gainIntegralLigne * integraleLigne + gainDeriveLigne * variation;
  correctionLigne = constrain(correctionLigne, -limiteCorrection, limiteCorrection);
  erreurPrecedenteLigne = erreur;

  // 100 PWM de consigne correspond au reglage deja teste de 45 tr/min.
  // Le mode encodeur conserve sa regulation de vitesse pendant le suivi.
  float vitesseCroisiere = vitesseLigne * vitesseCroisierePwm / 100.0;
  if (estAttentif) {
    // Ralentir avant le T pour lire la barre plusieurs fois.
    vitesseCroisiere = vitesseAttentif * vitesseCroisierePwm / 100.0;
  }
  float vitesseGauche = vitesseCroisiere;
  float vitesseDroite = vitesseCroisiere;
  if (correctionLigne > 0) {
    vitesseDroite -= 2 * correctionLigne;
  }
  else {
    vitesseGauche += 2 * correctionLigne;
  }
  vitesseGauche = constrain(vitesseGauche, 0.0f, vitesseCroisiere);
  vitesseDroite = constrain(vitesseDroite, 0.0f, vitesseCroisiere);
  if (missionEnCours && !chronometreEnCours) {
    debutChronometre = temps;
    chronometreEnCours = true;
  }
  encoderLeft.runSpeed(vitesseGauche);
  encoderRight.runSpeed(-vitesseDroite);
  return false;
}

void actualiserDelParcours() {
  anneau.setColor(0, 0, 0);
  for (int indice = 0; indice < 6; indice++) {
    int numeroDelProgression = delDevant[indice];
    int numeroDelColis = delDerriere[indice];
    if (avantDernierChiffreDa % 2 != 0) {
      numeroDelProgression = delDerriere[indice];
      numeroDelColis = delDevant[indice];
    }
    if (indice < nombreCheckpoints) {
      anneau.setColor(numeroDelProgression, 50, 0, 50);
    }
    if (colisDepose) {
      anneau.setColor(numeroDelColis, 0, 50, 0);
    } else if (colisRecupere) {
      anneau.setColor(numeroDelColis, 50, 20, 0);
    }
  }
  anneau.show();
  delParcoursAActualiser = false;
}

void animerArcEnCiel(unsigned long temps) {
  for (int indice = 0; indice < nombreDel; indice++) {
    int teinte = (temps / 30 + indice * 256 / nombreDel) % 256;
    int rouge = 0;
    int vert = 0;
    int bleu = 0;
    if (teinte < 85) {
      rouge = 255 - teinte * 3;
      vert = teinte * 3;
    } else if (teinte < 170) {
      teinte -= 85;
      vert = 255 - teinte * 3;
      bleu = teinte * 3;
    } else {
      teinte -= 170;
      bleu = 255 - teinte * 3;
      rouge = teinte * 3;
    }
    anneau.setColor(indice + 1, rouge / 5, vert / 5, bleu / 5);
  }
  anneau.show();
}

void animationTask(unsigned long temps) {
  static unsigned long derniereAnimation = 0;
  bool arcEnCielDemarrage = appState == DEMARRAGE && temps - debutSequenceDemarrage < 3000;
  if (appState == TERMINE || arcEnCielDemarrage) {
    if (temps - derniereAnimation >= 30) {
      derniereAnimation = temps;
      animerArcEnCiel(temps);
    }
  } else if (delParcoursAActualiser) {
    actualiserDelParcours();
  }
  if (klaxonActif) {
    if (temps - debutKlaxon >= 200) {
      klaxonActif = false;
      klaxon.noTone();
    } else {
      // Dix millisecondes donnent plusieurs oscillations audibles, puis on relit STOP.
      klaxon.tone(2000, 10);
    }
  }
}

void preparerMission() {
  dernierCoteLigne = 0;
  ligneVue = false;
  anglePerteValide = false;
  angleDepuisPerte = 0;
  effacerMemoireT();
  tVerrouille = false;
  lecturesHorsT = 0;
  dernierePositionSuivie = 0;
  mesuresUrgence = 0;
  distanceCentrageT = distanceCentreVariationEmbranchement;
  missionEnCours = true;
  chronometreEnCours = false;
  chronometreArrete = 0;
  prochainCheckpointT = 3;
  checkpointAEnvoyer = 0;
  nombreCheckpoints = 0;
  colisRecupere = false;
  colisDepose = false;
  checkpointAAtteint = false;
  pauseCheckpointATerminee = false;
  finRubanColisEnCours = false;
  debutPauseCheckpointA = 0;
  debutFinRubanColis = 0;
  objectifManuelAtteint = false;
  alignementStationnement = false;
  phaseParcours = DEPART_SUR_BLANC;
  sonarPret = false;
  delParcoursAActualiser = false;
  anneau.setColor(0, 0, 0);
  anneau.show();
  changerEtat(DEMARRAGE);
}

void etatAttente(unsigned long temps) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    Serial.println("Etat : ATTENTE | C, GO, MAN ou STOP");
  }
  bool transitionArret = demandeArret;
  bool transitionCalibration = demandeCalibration;
  bool transitionSuivi = demandeSuivi;
  if (transitionArret) {
    firstTime = true;
    changerEtat(ATTENTE);
  } else if (transitionCalibration) {
    firstTime = true;
    changerEtat(CALIBRATION);
  } else if (transitionSuivi) {
    if (!lireCapteurs() || !calculerPosition()) {
      interrompreCalibration("lecture de depart invalide");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    firstTime = true;
    preparerMission();
  }
  (void)temps;
}

void etatCalibration(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long derniereRotationCalibration = 0;
  static unsigned long dernierMessageCalibration = 0;
  static float angleControleCalibration = 0;
  if (demandeArret) {
    firstTime = true;
    estCalibre = false;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    Serial.println("Etat : CALIBRATION");
    Serial.println("Etalonnage du gyro : garder le robot immobile avant la rotation");
    estCalibre = false;
    lecturePrete = false;
    lignePresente = false;
    Wire.clearWireTimeoutFlag();
    gyro.begin();
    gyro.update();
    if (Wire.getWireTimeoutFlag()) {
      gyroscopePret = false;
      interrompreCalibration("initialisation du gyroscope interrompue");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    temps = millis();
    debutCalibration = temps;
    derniereLecture = temps;
    derniereRotationCalibration = temps;
    dernierMessageCalibration = temps;
    angleControleCalibration = 0;
    anglePrecedent = gyro.getAngleZ();
    angleParcouru = 0;
    for (int i = 0; i < nombreCapteurs; i++) {
      capteurs[i].valeurMinimale = 1023;
      capteurs[i].valeurMaximale = 0;
      capteurs[i].valeurLueNormalisee = 0;
    }
    if (!lireCapteurs()) {
      interrompreCalibration("lecture LyneTracker invalide");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    return;
  }

  float angle = gyro.getAngleZ();
  if (!gyroscopePret || !isfinite(angle)) {
    interrompreCalibration("angle invalide");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  float variation = angle - anglePrecedent;
  if (variation > 180) {
    variation -= 360;
  }
  else if (variation < -180) {
    variation += 360;
  }
  if (fabs(variation) > 90) {
    interrompreCalibration("variation du gyroscope incoherente");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  angleParcouru += variation;
  anglePrecedent = angle;
  if (fabs(angleParcouru - angleControleCalibration) >= 1) {
    derniereRotationCalibration = temps;
    angleControleCalibration = angleParcouru;
  }
  if (temps - dernierMessageCalibration >= periodeTelemetrie) {
    dernierMessageCalibration = temps;
    Serial.print("Calibration : ");
    Serial.print(fabs(angleParcouru), 1);
    Serial.println(" / 360 degres");
  }

  bool transitionTemps = temps - debutCalibration >= dureeMaximaleCalibration;
  bool transitionEffort = abs(encoderLeft.getCurPwm()) >= seuilPwmArret || abs(encoderRight.getCurPwm()) >= seuilPwmArret;
  bool transitionSansRotation = temps - derniereRotationCalibration >= tempsSansRotation;
  bool transitionFin = fabs(angleParcouru) >= angleCalibration;
  if (transitionSansRotation) {
    interrompreCalibration("angle gyro sans progression pendant la calibration");
    firstTime = true;
    changerEtat(ATTENTE);
  } else if (transitionTemps || transitionEffort) {
    interrompreCalibration("rotation interrompue : verifier duree, roues et encodeurs");
    firstTime = true;
    changerEtat(ATTENTE);
  } else if (transitionFin) {
    Serial.print("Angle total de calibration : ");
    Serial.println(fabs(angleParcouru), 1);
    firstTime = true;
    changerEtat(ATTENTE);
    estCalibre = calibrationValide();
    afficherBilan();
    if (estCalibre) {
      Serial.println("Calibration terminee : moteurs arretes, envoyer GO");
    }
    else {
      Serial.println("Calibration insuffisante : les cinq capteurs doivent voir noir et blanc");
    }
  } else {
    if (temps - derniereLecture >= periodeLecture) {
      derniereLecture = temps;
      if (!lireCapteurs()) {
        interrompreCalibration("lecture LyneTracker invalide");
        firstTime = true;
        changerEtat(ATTENTE);
        return;
      }
    }
    int vitesse = vitesseCalibration;
    if (angleCalibration - fabs(angleParcouru) <= angleRalentissementCalibration) {
      vitesse = vitesseFinCalibration;
    }
    encoderLeft.runSpeed(vitesse);
    encoderRight.runSpeed(vitesse);
  }
}

void etatSuivreLigne(unsigned long temps) {
  static bool firstTime = true;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    preparerSuivi(temps);
    positionTask(temps);
    Serial.println("Etat : SUIVRE_LIGNE");
    if (lecturePrete) {
      Serial.print("Entree suivi IR : ");
      for (int indice = 0; indice < nombreCapteurs; indice++) {
        Serial.print(capteurs[indice].valeurLueNormalisee);
        Serial.print(" ");
      }
      Serial.print("| position : ");
      Serial.println(positionLigne);
    }
    return;
  }
  positionTask(temps);
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (phaseParcours == ALLER_VERS_COLIS) {
    if (!checkpointAAtteint && ligneVue && lignePresente && !rechercheCourbeEnCours && sonarPret && distanceSonar <= distanceDetectionColis) {
      checkpointAAtteint = true;
      debutPauseCheckpointA = temps;
      enregistrerCheckpoint(1);
      arreterMoteurs();
      actualiserDelParcours();
      anneau.setColor(2, 50, 0, 0);
      anneau.setColor(9, 50, 0, 0);
      anneau.show();
      Serial.println("Checkpoint A : DEL 2 et 9 rouges pendant 3 secondes");
      return;
    }
    if (checkpointAAtteint && !pauseCheckpointATerminee) {
      if (temps - debutPauseCheckpointA < 3000) {
        arreterMoteurs();
        return;
      }
      pauseCheckpointATerminee = true;
      actualiserDelParcours();
      Serial.println("Checkpoint A termine : suivre la ligne jusqu'au bout");
    }


    if (checkpointAAtteint && nouvelleLectureCapteurs) {
      if (!lignePresente) {


        if (!finRubanColisEnCours) {
          finRubanColisEnCours = true;
          debutFinRubanColis = temps;

          Serial.println("Fin du ruban vers le colis : confirmation");
        }
      } else {
        finRubanColisEnCours = false;
      }
    }
    if (checkpointAAtteint && finRubanColisEnCours) {
      arreterMoteurs();
      if (temps - debutFinRubanColis >= confirmationPerteLigne) {
        Serial.println("Fin du ruban confirmee : approche du colis");
        firstTime = true;
        changerEtat(APPROCHE_COLIS);
      }
      return;
    }
    if (checkpointAAtteint && sonarPret && distanceSonar <= distanceArretColis) {
      demanderArret("colis : fin du ruban non detectee");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
  }
  // Reconnaître aussi le T avant l'alerte sonar si l'objet est placé trop près.
  if (phaseParcours == EMBRANCHEMENTS && tConfirme(temps)) {
    firstTime = true;
    commencerVerificationT(distanceCentreVariationEmbranchement);
    return;
  }
  bool transitionAttentif = phaseParcours == EMBRANCHEMENTS && !rechercheCourbeEnCours && sonarPret && distanceSonar <= distanceVigilance;
  if (transitionAttentif) {
    firstTime = true;
    changerEtat(ATTENTIF);
    return;
  }
  avancerSurLigne(temps, false);
  bool transitionArret = demandeArret;

  if (transitionArret) {
    firstTime = true;
    changerEtat(ATTENTE);
  }
}

void etatAttentif(unsigned long temps) {
  static bool firstTime = true;
  static int mesuresSansObjet = 0;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    mesuresSansObjet = 0;
    Serial.println("Etat : ATTENTIF");
  }
  positionTask(temps);
  if (!demandeArret && tConfirme(temps)) {
    firstTime = true;
    commencerVerificationT(distanceCentreVariationEmbranchement);
    return;
  }
  if (nouvelleMesureSonar) {
    if (sonarPret && distanceSonar <= distanceFinVigilance) {

      mesuresSansObjet = 0;
    } else {
      mesuresSansObjet++;
    }
  }
  bool transitionObjetDisparu = mesuresSansObjet >= nombreMesuresFinVigilance && !rechercheCourbeEnCours && !perteLigneEnCours;
  if (transitionObjetDisparu) {
    Serial.println("Objet de signalisation disparu : retour au suivi");
    firstTime = true;
    changerEtat(SUIVRE_LIGNE);
    return;
  }
  bool transitionFinLigne = avancerSurLigne(temps, true);
  bool transitionArret = demandeArret;
  if (transitionArret) {
    firstTime = true;
    changerEtat(ATTENTE);
  } else if (transitionFinLigne) {
    // La ligne etait centree puis a disparu : le robot vient de franchir la barre.
    Serial.println("Fin de ligne centree en mode attentif : T deduit");
    firstTime = true;
    commencerVerificationT(distanceCentreApresBarre);
  }
}

void etatDemiTour(unsigned long temps) {
  static bool firstTime = true;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  static unsigned long debutDemiTour = 0;
  static unsigned long debutPause = 0;
  static unsigned long derniereRotation = 0;
  static float angleControle = 0;
  static int sensPivot = 1;

  static bool enPause = false;
  if (firstTime) {
    firstTime = false;
    debutDemiTour = temps;
    derniereRotation = temps;
    angleControle = angleDepuisPerte;
    enPause = false;
    sensPivot = 1;
    if (dernierCoteLigne < 0) {
      sensPivot = -1;
    }
    derniereLecture = temps - periodeLecture;
    Serial.println("Etat : DEMI_TOUR");
  }
  if (!estCalibre || !ligneVue) {
    demanderArret("ligne et calibration requises");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (!suivreAnglePerte()) {
    demanderArret("gyroscope indisponible pendant le demi-tour");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  positionTask(temps);
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (!lecturePrete) {
    return;
  }
  bool transitionEffort = abs(encoderLeft.getCurPwm()) >= seuilPwmArret || abs(encoderRight.getCurPwm()) >= seuilPwmArret;
  bool transitionTemps = temps - debutDemiTour >= dureeMaximaleDemiTour;
  if (transitionEffort || transitionTemps) {
    demanderArret("demi-tour interrompu : verifier roues, gyroscope et duree");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }

  float erreurAngle = angleDemiTour - fabs(angleDepuisPerte);
  if (fabs(angleDepuisPerte - angleControle) >= 1) {
    derniereRotation = temps;
    angleControle = angleDepuisPerte;
  }
  if (fabs(erreurAngle) <= toleranceDemiTour) {
    arreterMoteurs();
    if (!enPause) {
      enPause = true;
      debutPause = temps;
    }
    if (temps - debutPause >= pauseDemiTour) {
      Serial.print("Demi-tour termine : ");
      Serial.println(fabs(angleDepuisPerte), 1);
      ligneVue = false;
      dernierCoteLigne = 0;
      anglePerteValide = false;
      firstTime = true;
      sonarPret = false;
      if (phaseParcours == RETOUR_DU_COLIS) {
        changerEtat(RECHERCHE_LIGNE);
      } else {
        changerEtat(SUIVRE_LIGNE);
      }
    }
    return;
  }
  enPause = false;

  if (temps - derniereRotation >= tempsSansRotation) {
    demanderArret("rotation absente : verifier gyroscope et moteurs");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  int vitessePivot = vitesseDemiTour;
  if (fabs(erreurAngle) <= 30) {
    vitessePivot = vitesseFinDemiTour;
  }
  vitessePivot *= sensPivot;
  if (erreurAngle < 0) {
    vitessePivot = -vitessePivot;
  }
  encoderLeft.runSpeed(vitessePivot);
  encoderRight.runSpeed(vitessePivot);
}

void etatDemarrage(unsigned long temps) {
  static bool firstTime = true;
  static int etapePrecedente = -1;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutSequenceDemarrage = temps;
    etapePrecedente = -1;
    Serial.println("Etat : DEMARRAGE");
  }
  unsigned long tempsEcoule = temps - debutSequenceDemarrage;
  int etape = tempsEcoule / 1000;
  if (etape == etapePrecedente) {
    return;
  }
  etapePrecedente = etape;
  if (tempsEcoule >= 6000) {
    anneau.setColor(0, 0, 0);
    anneau.show();
    Serial.println("GO! Boy");
    firstTime = true;
    changerEtat(RECHERCHE_LIGNE);
  } else if (etape == 3) {
    anneau.setColor(50, 0, 0);
    anneau.show();
    Serial.println("3");
  } else if (etape == 4) {
    anneau.setColor(50, 50, 0);
    anneau.show();
    Serial.println("2");
  } else if (etape == 5) {
    anneau.setColor(0, 50, 0);
    anneau.show();
    Serial.println("1");
  }
}

void etatStationnement(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long debutStationnement = 0;
  static unsigned long dernierEchoStationnement = 0;
  static float capStationnement = 0;
  static long positionGaucheDepart = 0;
  static long positionDroiteDepart = 0;
  static int lecturesBlanches = 0;
  static bool ligneDuTQuittee = false;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutStationnement = temps;
    dernierEchoStationnement = temps;
    capStationnement = gyro.getAngleZ();
    positionGaucheDepart = encoderLeft.getCurPos();
    positionDroiteDepart = encoderRight.getCurPos();
    lecturesBlanches = 0;
    ligneDuTQuittee = false;
    derniereLecture = temps - periodeLecture;

    sonarPret = false;
    sonarHorsPortee = false;
    Serial.println("Etat : STATIONNEMENT | entree dans le casier");
  }
  positionTask(temps);
  float distanceGauche = fabs((float)(encoderLeft.getCurPos() - positionGaucheDepart)) * tourRoueCm / 360.0;
  float distanceDroite = fabs((float)(encoderRight.getCurPos() - positionDroiteDepart)) * tourRoueCm / 360.0;
  bool transitionLimite = distanceGauche >= distanceMaximaleStationnement || distanceDroite >= distanceMaximaleStationnement;
  bool transitionDelai = temps - debutStationnement >= dureeMaximaleStationnement;
  if (demandeArret || !estCalibre || effortTropEleve() || transitionLimite || transitionDelai) {
    demanderArret("stationnement : capteur, effort, distance ou temps maximum");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (nouvelleLectureCapteurs && !ligneDuTQuittee) {
    if (!lignePresente) {
      lecturesBlanches++;
    } else {
      lecturesBlanches = 0;
    }
    if (lecturesBlanches >= 2) {
      ligneDuTQuittee = true;
    }
  }
  
  if (!sonarPret && !sonarHorsPortee) {
    arreterMoteurs();
    if (temps - dernierEchoStationnement >= dureeSansEchoColis) {
      demanderArret("stationnement : objet de repere sans echo");
      firstTime = true;
      changerEtat(ATTENTE);
    }
    return;
  }
  dernierEchoStationnement = temps;
  // Le robot doit avancer dans le casier : les encodeurs mesurent l'entree.
  bool avanceSuffisante = distanceGauche >= distanceEntreeStationnement && distanceDroite >= distanceEntreeStationnement;
  bool transitionEntree = avanceSuffisante && ligneDuTQuittee;
  // L'objet devant le casier est trop proche pour continuer.
  bool transitionDistance = sonarPret && distanceSonar <= distanceArretStationnement;
  if (transitionEntree || transitionDistance) {
    arreterMoteurs();
    // Le depot est represente par les DEL : aucun prehenseur sur ce robot.
    colisRecupere = false;
    colisDepose = true;
    enregistrerCheckpoint(5);
    firstTime = true;
    changerEtat(MANUEL);
    return;
  }
  avancerAvecCap(temps, capStationnement, vitesseStationnement);
}

void etatManuel(unsigned long temps) {
  static bool firstTime = true;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    directionManuelle = IMMOBILE;
    Serial.println("Etat : MANUEL | WASD, T arrete, STOP termine");
  }
  bool commandeExpiree = temps - derniereCommandeManuelle >= delaiCommandeManuelle;
  if (commandeExpiree) {
    directionManuelle = IMMOBILE;
  }
  if (directionManuelle == AVANCER) {
    if (sonarPret && distanceSonar <= distanceArretSecurite) {
      arreterMoteurs();
      directionManuelle = IMMOBILE;
      // F est envoye une seule fois ; le conducteur peut encore reculer.
      if (missionEnCours && colisDepose && !objectifManuelAtteint) {
        objectifManuelAtteint = true;
        enregistrerCheckpoint(6);
        Serial.println("Checkpoint F : envoyer STOP pour figer le chronometre");
      }
      return;
    }
    if (!sonarPret && !sonarHorsPortee) {
      arreterMoteurs();
      return;
    }
    encoderLeft.setTarPWM(vitesseCroisierePwm);
    encoderRight.setTarPWM(-vitesseCroisierePwm);
  } else if (directionManuelle == RECULER) {
    encoderLeft.setTarPWM(-vitesseCroisierePwm);
    encoderRight.setTarPWM(vitesseCroisierePwm);
  } else if (directionManuelle == GAUCHE) {
    encoderLeft.setTarPWM(-vitesseCroisierePwm);
    encoderRight.setTarPWM(-vitesseCroisierePwm);
  } else if (directionManuelle == DROITE) {
    encoderLeft.setTarPWM(vitesseCroisierePwm);
    encoderRight.setTarPWM(vitesseCroisierePwm);
  } else {
    arreterMoteurs();
  }
}

void etatTermine(unsigned long temps) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    arreterChronometre();
    Serial.println("Etat : TERMINE | chronometre fige, arc-en-ciel");
  }
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
  } else if (demandeCalibration) {
    firstTime = true;
    changerEtat(CALIBRATION);
  } else if (demandeSuivi) {
    if (!lireCapteurs() || !calculerPosition()) {
      interrompreCalibration("lecture de depart invalide");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    firstTime = true;
    preparerMission();
  }
  (void)temps;
}

void etatVerification(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long debutVerification = 0;
  static long debutRoueGaucheT = 0;
  static long debutRoueDroiteT = 0;
  static int mesuresLibres = 0;
  static int mesuresBloquees = 0;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutVerification = temps;
    debutRoueGaucheT = encoderLeft.getCurPos();
    debutRoueDroiteT = encoderRight.getCurPos();
    mesuresLibres = 0;
    mesuresBloquees = 0;
    nouvelleMesureSonar = false;
    sonarPret = false;
    sonarHorsPortee = false;
    Serial.println("Etat : VERIFICATION");
    if (etapeVerification == CENTRER_T) {
      if (phaseParcours == DEPART_SUR_BLANC) {
        Serial.println("Centrage avant le premier virage");
      } else {
        Serial.println("Centrage sur le T");
      }
    }
    else if (etapeVerification == VERIFIER_DROITE) {
      Serial.println("Verification a droite");
    }
    else {
      Serial.println("Verification a gauche");
    }
    return;
  }
  if (!estCalibre || effortTropEleve()) {
    demanderArret("verification : calibration ou effort invalide");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (etapeVerification == CENTRER_T) {
    float degresGauche = fabs((float)(encoderLeft.getCurPos() - debutRoueGaucheT));
    float degresDroite = fabs((float)(encoderRight.getCurPos() - debutRoueDroiteT));
    float degresParcourus = degresGauche;
    if (degresDroite < degresParcourus) {
      degresParcourus = degresDroite;
    }
    float distanceParcourueT = degresParcourus * tourRoueCm / 360.0;
    bool transitionCentrage = distanceParcourueT >= distanceCentrageT;
    bool transitionDelai = temps - debutVerification >= dureeMaximaleCentrageT;
    if (transitionDelai) {
      demanderArret("centrage du T : temps maximum");
      firstTime = true;
      changerEtat(ATTENTE);
    } else if (transitionCentrage) {
      if (phaseParcours == DEPART_SUR_BLANC) {
        angleVirageDemande = anglePremierVirage;
      } else {
        // DA pair : la droite est toujours examinee en premier au T.
        etapeVerification = VERIFIER_DROITE;
        angleVirageDemande = angleVirageDroite;
        if (dernierChiffreDa % 2 != 0) {
          angleVirageDemande = -angleVirageDroite;
        }
      }
      firstTime = true;
      changerEtat(VIRAGE);
    } else {
      encoderLeft.runSpeed(vitesseCentrageT);
      encoderRight.runSpeed(-vitesseCentrageT);
    }
    return;
  }
  bool transitionDelai = temps - debutVerification >= dureeMaximaleMesureCote;
  if (transitionDelai) {
    demanderArret("mesure laterale invalide ou instable");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (!nouvelleMesureSonar) {
    return;
  }
  if (sonarPret && distanceSonar < distanceCoteBloque) {
    mesuresBloquees++;
    mesuresLibres = 0;
  } else if (sonarPret || sonarHorsPortee) {
    mesuresLibres++;
    mesuresBloquees = 0;
  } else {
    mesuresLibres = 0;
    mesuresBloquees = 0;
  }
  bool transitionLibre = mesuresLibres >= nombreMesuresCote;
  bool transitionBloque = mesuresBloquees >= nombreMesuresCote;
  if (transitionLibre) {
    if (etapeVerification == VERIFIER_DROITE) {
      Serial.println("Droite libre : reprise du suivi");
    }
    else {
      Serial.println("Gauche libre : reprise du suivi");
    }
    if (sonarHorsPortee) {
      Serial.println("Sans echo : cote presume hors portee");
    }
    ligneVue = false;
    dernierCoteLigne = 0;
    effacerMemoireT();
    sonarPret = false;
    enregistrerCheckpointT();
    firstTime = true;
    changerEtat(SUIVRE_LIGNE);
  } else if (transitionBloque) {
    if (etapeVerification == VERIFIER_DROITE) {
      Serial.println("Droite bloquee : regarder a gauche");
      etapeVerification = VERIFIER_GAUCHE;
      angleVirageDemande = angleVersGauche;
      if (dernierChiffreDa % 2 != 0) {
        angleVirageDemande = -angleVersGauche;
      }
      firstTime = true;
      changerEtat(VIRAGE);
    } else {
      Serial.println("T sans issue : alignement vers le casier");
      enregistrerCheckpointT();
      // Apres droite +90, puis gauche -180, revenir de +90 vers le casier.
      angleVirageDemande = angleVirageDroite;
      if (dernierChiffreDa % 2 != 0) {
        angleVirageDemande = -angleVirageDroite;
      }
      alignementStationnement = true;
      firstTime = true;
      changerEtat(VIRAGE);
    }
  }
}

void etatVirage(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long debutVirage = 0;
  static unsigned long derniereRotation = 0;
  static unsigned long debutPause = 0;
  static float anglePrecedentVirage = 0;
  static float angleParcouruVirage = 0;
  static float angleControle = 0;
  static bool enPause = false;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutVirage = temps;
    derniereRotation = temps;
    anglePrecedentVirage = gyro.getAngleZ();
    angleParcouruVirage = 0;
    angleControle = 0;
    enPause = false;
    Serial.print("Etat : VIRAGE | angle ");
    Serial.println(angleVirageDemande);
  }
  float angleActuel = gyro.getAngleZ();
  float variationAngle = angleActuel - anglePrecedentVirage;
  if (variationAngle > 180) {
    variationAngle -= 360;
  }
  else if (variationAngle < -180) {
    variationAngle += 360;
  }
  bool transitionInvalide = !estCalibre || !isfinite(variationAngle) || fabs(variationAngle) > 90;
  bool transitionEffort = effortTropEleve();
  bool transitionDelai = temps - debutVirage >= dureeMaximaleDemiTour;
  if (transitionInvalide || transitionEffort || transitionDelai) {
    demanderArret("virage interrompu : capteur, effort ou duree");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  angleParcouruVirage += variationAngle;
  anglePrecedentVirage = angleActuel;
  if (fabs(angleParcouruVirage) > 30 && angleParcouruVirage * angleVirageDemande < 0) {
    demanderArret("sens du virage incorrect : verifier le gyroscope");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (fabs(angleParcouruVirage - angleControle) >= 1) {
    derniereRotation = temps;
    angleControle = angleParcouruVirage;
  }
  float erreurAngle = angleVirageDemande - angleParcouruVirage;
  bool transitionAngle = fabs(erreurAngle) <= toleranceDemiTour;
  if (transitionAngle) {
    arreterMoteurs();
    if (!enPause) {
      enPause = true;
      debutPause = temps;
    }
    bool transitionStabilise = temps - debutPause >= pauseDemiTour;
    if (transitionStabilise) {
      firstTime = true;
      if (alignementStationnement) {
        alignementStationnement = false;
        changerEtat(STATIONNEMENT);
      } else if (phaseParcours == DEPART_SUR_BLANC) {
        phaseParcours = ALLER_VERS_COLIS;
        ligneVue = false;
        dernierCoteLigne = 0;
        sonarPret = false;
        changerEtat(SUIVRE_LIGNE);
      } else {
        changerEtat(VERIFICATION);
      }
    }
    return;
  }
  enPause = false;
  bool transitionSansRotation = temps - derniereRotation >= tempsSansRotation;
  if (transitionSansRotation) {
    demanderArret("virage : rotation absente");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  int vitessePivot = vitesseDemiTour;
  if (fabs(erreurAngle) <= 30) {
    vitessePivot = vitesseFinDemiTour;
  }
  if (erreurAngle < 0) {
    vitessePivot = -vitessePivot;
  }
  encoderLeft.runSpeed(vitessePivot);
  encoderRight.runSpeed(vitessePivot);
}

void etatRechercheLigne(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long debutRecherche = 0;
  static float capRecherche = 0;
  static int lecturesSurLigne = 0;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutRecherche = temps;
    capRecherche = gyro.getAngleZ();
    lecturesSurLigne = 0;
    derniereLecture = temps - periodeLecture;
    Serial.println("Etat : RECHERCHE_LIGNE");
  }
  bool transitionDelai = temps - debutRecherche >= dureeMaximaleRechercheLigne;
  if (!estCalibre || effortTropEleve() || transitionDelai) {
    demanderArret("recherche de ligne interrompue");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  positionTask(temps);
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (nouvelleLectureCapteurs) {
    if (ligneNoireFrancheDetectee()) {
      lecturesSurLigne++;
    } else {
      lecturesSurLigne = 0;
    }
  }
  bool transitionLigne = lecturesSurLigne >= 2;
  if (transitionLigne) {
    firstTime = true;
    if (phaseParcours == DEPART_SUR_BLANC) {
      Serial.println("Ligne de depart trouvee : preparer le premier virage");
      distanceCentrageT = distanceCentreVariationEmbranchement;
      etapeVerification = CENTRER_T;
      changerEtat(VERIFICATION);
    } else {
      Serial.println("Ligne retrouvee : suivre vers les embranchements");
      phaseParcours = EMBRANCHEMENTS;
      ligneVue = false;
      dernierCoteLigne = 0;
      sonarPret = false;
      changerEtat(SUIVRE_LIGNE);
    }
    return;
  }
  int vitesse = vitesseRecherche;
  if (phaseParcours == DEPART_SUR_BLANC) {
    vitesse = vitesseDepartBlanc;
  }
  avancerAvecCap(temps, capRecherche, vitesse);
}

void etatApprocheColis(unsigned long temps) {
  static bool firstTime = true;
  static unsigned long debutApproche = 0;
  static unsigned long dernierEchoValide = 0;
  static unsigned long dernierDiagnosticSonar = 0;
  static float capApproche = 0;
  static bool balayageEnCours = false;
  static int sensBalayage = 1;
  static int mesuresBoiteRetrouvee = 0;
  static unsigned long derniereRotationBalayage = 0;
  static float angleControleBalayage = 0;
  if (demandeArret) {
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  if (firstTime) {
    firstTime = false;
    arreterMoteurs();
    debutApproche = temps;
    balayageEnCours = false;
    sensBalayage = 1;
    mesuresBoiteRetrouvee = 0;
    derniereRotationBalayage = temps;
    angleControleBalayage = gyro.getAngleZ();
    dernierEchoValide = temps;
    dernierDiagnosticSonar = temps - 500;
    capApproche = gyro.getAngleZ();
    actualiserDelParcours();
    Serial.println("Etat : APPROCHE_COLIS | fin du ruban confirmee");
  }
  if (nouvelleMesureSonar && temps - dernierDiagnosticSonar >= 500) {
    dernierDiagnosticSonar = temps;
    Serial.print("Sonar colis : ");
    if (sonarPret) {
      Serial.print(distanceSonar, 1);
      Serial.println(" cm");
    } else {
      Serial.println("sans echo");
    }
    Serial.print("Cap colis : ");
    Serial.print(gyro.getAngleZ(), 1);
    Serial.print(" | cible : ");
    Serial.println(capApproche, 1);
  }
  positionTask(temps);
  bool transitionDelai = temps - debutApproche >= dureeMaximaleApprocheColis;
  if (demandeArret || !estCalibre || effortTropEleve() || transitionDelai) {
    demanderArret("approche du colis interrompue");
    firstTime = true;
    changerEtat(ATTENTE);
    return;
  }
  bool boiteVue = sonarPret && distanceSonar <= distanceMaximaleBoite;
  if (!boiteVue) {
    mesuresBoiteRetrouvee = 0;
  }
  else if (balayageEnCours && nouvelleMesureSonar) {
    mesuresBoiteRetrouvee++;
  }
  if (!boiteVue || (balayageEnCours && mesuresBoiteRetrouvee < 2)) {
    if (temps - dernierEchoValide >= dureeRepriseEchoColis) {
      demanderArret("colis : mesure sonar perdue");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    // Une mesure manquee isolee ne justifie pas de pivoter.
    if (temps - dernierEchoValide < attenteAvantBalayageColis) {
      arreterMoteurs();
      return;
    }
    if (!balayageEnCours) {
      balayageEnCours = true;
      derniereRotationBalayage = temps;
      angleControleBalayage = gyro.getAngleZ();
      float ecartInitial = angleControleBalayage - capApproche;
      while (ecartInitial > 180) {
        ecartInitial -= 360;
      }
      while (ecartInitial < -180) {
        ecartInitial += 360;
      }
      sensBalayage = 1;
      if (ecartInitial > 0) {
        sensBalayage = -1;
      }
      Serial.println("Colis : echo perdu, balayage pour retrouver la boite");
    }
    // Revenir vers le cap du colis si le robot a deja devie.
    float ecartCap = gyro.getAngleZ() - capApproche;
    while (ecartCap > 180) {
      ecartCap -= 360;
    }
    while (ecartCap < -180) {
      ecartCap += 360;
    }
    if (ecartCap <= -angleBalayageColis) {
      sensBalayage = 1;
    } else if (ecartCap >= angleBalayageColis) {
      sensBalayage = -1;
    }
    float variationBalayage = gyro.getAngleZ() - angleControleBalayage;
    if (variationBalayage > 180) {
      variationBalayage -= 360;
    } else if (variationBalayage < -180) {
      variationBalayage += 360;
    }
    if (fabs(variationBalayage) >= 1) {
      derniereRotationBalayage = temps;
      angleControleBalayage = gyro.getAngleZ();
    }
    if (temps - derniereRotationBalayage >= tempsSansRotation) {
      demanderArret("colis : gyroscope sans progression pendant le balayage");
      firstTime = true;
      changerEtat(ATTENTE);
      return;
    }
    encoderLeft.runSpeed(sensBalayage * vitesseBalayageColis);
    encoderRight.runSpeed(sensBalayage * vitesseBalayageColis);
    return;
  }
  if (balayageEnCours) {
    // Deux mesures de suite : la boite est dans le faisceau, garder ce cap.
    balayageEnCours = false;
    arreterMoteurs();
    capApproche = gyro.getAngleZ();
    Serial.print("Colis : boite retrouvee, nouveau cap ");
    Serial.println(capApproche, 1);
  }
  dernierEchoValide = temps;
  bool transitionColis = distanceSonar <= distanceArretColis;
  if (transitionColis) {
    Serial.println("Colis atteint a 20 cm : demi-tour");
    colisRecupere = true;
    enregistrerCheckpoint(2);
    angleDerniereLecture = gyro.getAngleZ();
    angleDepuisPerte = 0;
    anglePerteValide = true;
    phaseParcours = RETOUR_DU_COLIS;
    firstTime = true;
    changerEtat(DEMI_TOUR);
    return;
  }
  int vitesse = vitesseApprocheColis;
  if (distanceSonar <= 35) {
    vitesse = vitesseFinApprocheColis;
  }
  avancerAvecCap(temps, capApproche, vitesse);
}

void stateManager(unsigned long temps) {
  switch (appState) {
    case ATTENTE:
      etatAttente(temps);
      break;
    case CALIBRATION:
      etatCalibration(temps);
      break;
    case DEMARRAGE:
      etatDemarrage(temps);
      break;
    case RECHERCHE_LIGNE:
      etatRechercheLigne(temps);
      break;
    case SUIVRE_LIGNE:
      etatSuivreLigne(temps);
      break;
    case VIRAGE:
      etatVirage(temps);
      break;
    case APPROCHE_COLIS:
      etatApprocheColis(temps);
      break;
    case DEMI_TOUR:
      etatDemiTour(temps);
      break;
    case ATTENTIF:
      etatAttentif(temps);
      break;
    case VERIFICATION:
      etatVerification(temps);
      break;
    case STATIONNEMENT:
      etatStationnement(temps);
      break;
    case MANUEL:
      etatManuel(temps);
      break;
    case TERMINE:
      etatTermine(temps);
      break;
    default:
      arreterMoteurs();
      break;
  }
}

void telemetrieTask(unsigned long temps) {
  static int dernierEtatEnvoye = -1;
  static unsigned long dernierEnvoiMesures = 0;
  bool changementEtat = dernierEtatEnvoye != (int)appState;
  bool envoiMesures = temps - dernierEnvoiMesures >= periodeTelemetrie;
  bool envoiCheckpoint = checkpointAEnvoyer > 0;
  if (!changementEtat && !envoiMesures && !envoiCheckpoint) {
    return;
  }
  StaticJsonDocument<512> document;
  document["ts"] = temps;
  document["chrono"] = calculerChronometre(temps);
  if (changementEtat) {
    document["etat"] = (int)appState;
    dernierEtatEnvoye = (int)appState;
  }
  if (envoiMesures) {
    dernierEnvoiMesures = temps;
    document["gz"] = gyro.getAngleZ();
    JsonObject pwm = document.createNestedObject("pwm");
    pwm["l"] = encoderLeft.getCurPwm();
    pwm["r"] = encoderRight.getCurPwm();
    JsonArray valeursCapteurs = document.createNestedArray("capt");
    for (int indiceCapteur = 0; indiceCapteur < nombreCapteurs; indiceCapteur++) {
      valeursCapteurs.add(capteurs[indiceCapteur].valeurLueNormalisee);
    }
  }
  if (envoiCheckpoint) {
    document["cp"] = checkpointAEnvoyer;
    checkpointAEnvoyer = 0;
  }
  serializeJson(document, Serial);
  Serial.println("");
}

void setup() {
  Serial.begin(115200);
  arreterMoteurs();
  configurerEncodeurs();
  anneau.setpin(brocheDel);
  anneau.setColor(0, 0, 0);
  anneau.show();
  klaxon.setpin(brocheKlaxon);
  klaxon.noTone();
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  capteurLignePret = capteurDeLigne.begin(adresseCapteur);
  Wire.setWireTimeout(25000, true);
  if (Wire.getWireTimeoutFlag()) {
    capteurLignePret = false;
  }
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(adresseGyroscope);
  gyroscopePret = Wire.endTransmission() == 0;
  if (gyroscopePret) {
    gyro.begin();
  }
  if (Wire.getWireTimeoutFlag()) {
    gyroscopePret = false;
  }
  if (!capteurLignePret) {
    Serial.println("LyneTracker indisponible");
  }
  if (!gyroscopePret) {
    Serial.println("Gyroscope indisponible");
  }
}

void loop() {
  nouvelleLectureCapteurs = false;
  nouvelleMesureSonar = false;
  commandeTask();
  if (gyroscopePret) {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(adresseGyroscope);
    if (Wire.endTransmission() == 0) {
      gyro.update();
    }
    else {
      gyroscopePret = false;
    }
    if (Wire.getWireTimeoutFlag()) {
      gyroscopePret = false;
    }
  }
  currentTime = millis();
  bool mouvementEnCours = appState == CALIBRATION || appState == SUIVRE_LIGNE || appState == ATTENTIF || appState == DEMI_TOUR || appState == VERIFICATION || appState == VIRAGE || appState == RECHERCHE_LIGNE || appState == APPROCHE_COLIS || appState == STATIONNEMENT;
  if (mouvementEnCours && !demandeArret && (!gyroscopePret || !isfinite(gyro.getAngleZ()))) {
    demanderArret("communication gyroscope");
  }
  bool centrageEnCours = appState == VERIFICATION && etapeVerification == CENTRER_T;
  if (appState == SUIVRE_LIGNE || appState == ATTENTIF || appState == VERIFICATION || appState == RECHERCHE_LIGNE || appState == APPROCHE_COLIS || appState == STATIONNEMENT || appState == MANUEL) {
    sonarTask(currentTime);
    bool surveillanceObstacle = appState == SUIVRE_LIGNE || appState == ATTENTIF || centrageEnCours || appState == RECHERCHE_LIGNE || appState == APPROCHE_COLIS;
    if (nouvelleMesureSonar) {
      if (surveillanceObstacle && sonarPret && distanceSonar <= distanceArretUrgence) {
        mesuresUrgence++;
      } else {
        mesuresUrgence = 0;
      }
    }
    if (surveillanceObstacle && !demandeArret && mesuresUrgence >= 2) {
      mesuresUrgence = 0;
      demanderArret("obstacle trop proche");
    }
  }
  currentTime = millis();
  bool lectureAuRepos = appState == ATTENTE || appState == DEMARRAGE || appState == MANUEL || appState == TERMINE;
  if (lectureAuRepos && estCalibre && !demandeArret) {
    positionTask(currentTime);
  }
  stateManager(currentTime);
  aiderDemarrage(encoderLeft);
  aiderDemarrage(encoderRight);
  encoderLeft.loop();
  encoderRight.loop();
  telemetrieTask(currentTime);
  animationTask(currentTime);
}
