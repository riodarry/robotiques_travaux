#ifndef PARCOURS_LAB3_H
#define PARCOURS_LAB3_H

// Copie du labo 3 sans bonus, isolee pour garder ses noms.
namespace Labo3 {
// DA : 26, pair. Premier pivot a gauche, deuxieme a droite.
enum Etat {DEMARRAGE, SEGMENT_UN, PIVOT_UN, SEGMENT_DEUX, PIVOT_DEUX, SEGMENT_TROIS, DEMI_TOUR, FIN_ALLER, ARRET_SECURITE};

Etat appState = DEMARRAGE;
bool firstTime = true;

const int nombreDel = 12;
const int brocheDel = 44;

MeRGBLed anneau(PORT0, nombreDel);
MeUltrasonicSensor sonar(PORT_10);
MeGyro gyro(0, 0x69);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);

// Distances a modifier selon les consignes du professeur.
const float distanceSegmentUn = 120.0;
const float distanceSegmentTrois = 100.0;
const float distanceArret = 30.0;
const float toleranceDistance = 2.0;

const int vitesseAvance = 30; // tr/min avec regulation des encodeurs.
const int vitesseApproche = 20;
const int vitessePivot = 25;
const float zoneRalentissement = 15.0;

const double gainProportionnel = 3.0;
const double gainIntegral = 0.01;
const double gainDerive = 1.0;
const double correctionMaximale = 10.0;
const double sommeErreursMaximale = 500.0;

const int impulsionsEncodeur = 9;
const float rapportEncodeur = 39.267;
const float tourRoueCm = 20.26;

const int premierAngle = -90;
const int deuxiemeAngle = 90;
const int angleDemiTour = -180;
const float toleranceAngle = 2.0;

const unsigned long attenteDepart = 3000;
const unsigned long periodeSonar = 100;
const unsigned long attenteEcho = 25000;
const unsigned long periodeMessages = 250;
const unsigned long periodeClignotement = 50;
const unsigned long stabilisationPivot = 500;
const unsigned long tempsMaxPivot = 15000;
const unsigned long periodeCorrection = 40;
const unsigned long pauseCorrection = 200;

unsigned long currentTime = 0;

float distanceSonar = 400.0;
bool sonarPret = false;

long debutRoueGauche = 0;
long debutRoueDroite = 0;

float longueurSegmentDeux = 1.0;
int etapesTerminees = 0;

const char* motifArret = "";

unsigned long instantPivot = 0;
bool pivotEnPause = false;
float anglePrecedentPivot = 0.0;
float angleParcouruPivot = 0.0;
int ciblePivot = 0;

unsigned long dernierCalculPid = 0;
double sommeErreurs = 0.0;
double erreurPrecedentePid = 0.0;
double correctionDirection = 0.0;
bool pidEnMarche = false;

void afficherProgression(float progression, bool forcer = false);
void clignoterFin(unsigned long temps, bool commencer = false);
void avancerDroit(int vitesse, bool commencer = false);
void etatDistance(unsigned long temps, float objectifCm, Etat suivant);
void etatPivot(unsigned long temps, int angleVoulu, Etat suivant);
void arreterParcours(const char* raison);

void interruptionDroite() {
  if (digitalRead(encoderRight.getPortB()) == 0) {
    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
  }
}

void interruptionGauche() {
  if (digitalRead(encoderLeft.getPortB()) == 0) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}

// Configuration de ranger_straight du professeur.
void configurerEncodeurs() {
  attachInterrupt(encoderRight.getIntNum(), interruptionDroite, RISING);
  attachInterrupt(encoderLeft.getIntNum(), interruptionGauche, RISING);

  encoderRight.setPulse(impulsionsEncodeur);
  encoderLeft.setPulse(impulsionsEncodeur);

  encoderRight.setRatio(rapportEncodeur);
  encoderLeft.setRatio(rapportEncodeur);

  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);

  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);

  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}

void arreterMoteurs() {
  // Effacer l'ancien effort interne avant un changement de sens.
  encoderLeft.move(0, 0);
  encoderRight.move(0, 0);
  encoderLeft.pidPositionToPwm();
  encoderRight.pidPositionToPwm();

  encoderLeft.setTarPWM(0);
  encoderRight.setTarPWM(0);

  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);

  sommeErreurs = 0.0;
  erreurPrecedentePid = 0.0;
  correctionDirection = 0.0;
  pidEnMarche = false;
}

void eteindreAnneau() {
  anneau.setColor(0, 0, 0);
  anneau.show();
}

void afficherProgression(float progression, bool forcer) {
  static int ancienNombre = -1;
  static int anciennesEtapes = -1;

  if (progression < 0.0) {
    progression = 0.0;
  } else if (progression > 1.0) {
    progression = 1.0;
  }

  int nombreAllume = (int)(progression * 7.0);

  if (!forcer && nombreAllume == ancienNombre && etapesTerminees == anciennesEtapes) {
    return;
  }

  ancienNombre = nombreAllume;
  anciennesEtapes = etapesTerminees;

  anneau.setColor(0, 0, 0);

  for (int i = 1; i <= nombreAllume; i++) {
    anneau.setColor(i, 0, 10, 0);
  }

  for (int i = 0; i < etapesTerminees; i++) {
    anneau.setColor(nombreDel - i, 0, 10, 0);
  }

  anneau.show();
}

void clignoterFin(unsigned long temps, bool commencer) {
  static unsigned long dernierTemps = 0;
  static bool allume = false;

  if (commencer) {
    dernierTemps = temps;
    allume = false;
    eteindreAnneau();
    return;
  }

  if (temps - dernierTemps < periodeClignotement) {
    return;
  }

  dernierTemps = temps;
  allume = !allume;

  anneau.setColor(0, 0, 0);

  if (allume) {
    for (int i = 8; i <= nombreDel; i++) {
      anneau.setColor(i, 0, 10, 0);
    }
  }

  anneau.show();
}

void lireSonar(unsigned long temps) {
  static unsigned long dernierTemps = 0;

  if (temps - dernierTemps < periodeSonar) {
    return;
  }

  dernierTemps = temps;

  sonar.dWrite2(LOW);
  delayMicroseconds(2);

  sonar.dWrite2(HIGH);
  delayMicroseconds(10);

  sonar.dWrite2(LOW);
  pinMode(sonar.pin2(), INPUT);

  unsigned long dureeEcho = pulseIn(sonar.pin2(), HIGH, attenteEcho);
  float mesure = dureeEcho / 58.0;

  sonarPret = dureeEcho != 0 && mesure >= 2.0 && mesure < 400.0;

  if (sonarPret) {
    distanceSonar = mesure;
  }
}

// PD de ranger_straight, avec une petite integrale limitee.
void avancerDroit(int vitesse, bool commencer) {
  static double angleVoulu = 0.0;
  unsigned long maintenant = millis();

  if (commencer) {
    angleVoulu = gyro.getAngleZ();

    sommeErreurs = 0.0;
    erreurPrecedentePid = 0.0;
    correctionDirection = 0.0;

    dernierCalculPid = maintenant;
    pidEnMarche = true;
  }

  double erreur = gyro.getAngleZ() - angleVoulu;

  if (!isfinite(erreur)) {
    arreterParcours("Gyroscope : angle invalide");
    return;
  }

  if (commencer) {
    encoderLeft.runSpeed(vitesse);
    encoderRight.runSpeed(-vitesse);
    return;
  }

  if (erreur > 180.0) {
    erreur -= 360.0;
  } else if (erreur < -180.0) {
    erreur += 360.0;
  }

  if (!pidEnMarche) {
    sommeErreurs = 0.0;
    erreurPrecedentePid = erreur;
    dernierCalculPid = maintenant - periodeCorrection;
    pidEnMarche = true;
  }

  unsigned long tempsEcoule = maintenant - dernierCalculPid;

  if (tempsEcoule >= periodeCorrection) {
    if (tempsEcoule > pauseCorrection) {
      sommeErreurs = 0.0;
      erreurPrecedentePid = erreur;
      tempsEcoule = periodeCorrection;
    }

    // Les gains correspondent a un pas de 40 ms, comme dans le cours.
    double facteurTemps = tempsEcoule / (double)periodeCorrection;
    double nouvelleSomme = sommeErreurs + erreur * facteurTemps;

    if (nouvelleSomme > sommeErreursMaximale) {
      nouvelleSomme = sommeErreursMaximale;
    } else if (nouvelleSomme < -sommeErreursMaximale) {
      nouvelleSomme = -sommeErreursMaximale;
    }

    double variation = (erreur - erreurPrecedentePid) / facteurTemps;
    double correction = gainProportionnel * erreur + gainIntegral * nouvelleSomme + gainDerive * variation;

    bool integraleBloquee = (correction > correctionMaximale && erreur > 0.0) || (correction < -correctionMaximale && erreur < 0.0);

    if (!integraleBloquee) {
      sommeErreurs = nouvelleSomme;
    }

    correctionDirection = gainProportionnel * erreur + gainIntegral * sommeErreurs + gainDerive * variation;

    if (correctionDirection > correctionMaximale) {
      correctionDirection = correctionMaximale;
    } else if (correctionDirection < -correctionMaximale) {
      correctionDirection = -correctionMaximale;
    }

    erreurPrecedentePid = erreur;
    dernierCalculPid = maintenant;
  }

  int correctionMoteur = (int)round(correctionDirection);

  encoderLeft.runSpeed(vitesse - correctionMoteur);
  encoderRight.runSpeed(-vitesse - correctionMoteur);
}

float distanceParcourue() {
  long degresGauche = encoderLeft.getCurPos() - debutRoueGauche;
  long degresDroite = encoderRight.getCurPos() - debutRoueDroite;

  if (degresGauche < 0) {
    degresGauche = -degresGauche;
  }

  if (degresDroite < 0) {
    degresDroite = -degresDroite;
  }

  float moyenne = (degresGauche + degresDroite) / 2.0;

  return moyenne * tourRoueCm / 360.0;
}

void commencerSegment(int vitesse) {
  debutRoueGauche = encoderLeft.getCurPos();
  debutRoueDroite = encoderRight.getCurPos();

  afficherProgression(0.0, true);
  avancerDroit(vitesse, true);
}

// Meme sens sur les deux moteurs pour pivoter sur place.
void pivoter(int angleVoulu) {
  arreterMoteurs();

  pivotEnPause = false;
  anglePrecedentPivot = gyro.getAngleZ();
  angleParcouruPivot = 0.0;
  ciblePivot = angleVoulu;

  int vitesse = vitessePivot;

  if (angleVoulu < 0) {
    vitesse = -vitesse;
  }

  encoderLeft.runSpeed(vitesse);
  encoderRight.runSpeed(vitesse);
}

bool pivotTermine(unsigned long temps) {
  if (pivotEnPause) {
    return temps - instantPivot >= stabilisationPivot;
  }

  float angleActuel = gyro.getAngleZ();
  float variation = angleActuel - anglePrecedentPivot;

  // Le gyroscope passe de +180 a -180, ou l'inverse.
  if (variation > 180.0) {
    variation -= 360.0;
  } else if (variation < -180.0) {
    variation += 360.0;
  }

  angleParcouruPivot += variation;
  anglePrecedentPivot = angleActuel;

  int vitesse = vitessePivot;
  if (fabs(ciblePivot - angleParcouruPivot) <= 20) {
    vitesse = 15;
  }
  if (ciblePivot < 0) {
    vitesse = -vitesse;
  }
  encoderLeft.runSpeed(vitesse);
  encoderRight.runSpeed(vitesse);

  bool angleAtteint = false;

  if (ciblePivot > 0) {
    angleAtteint = angleParcouruPivot >= ciblePivot - toleranceAngle;
  } else {
    angleAtteint = angleParcouruPivot <= ciblePivot + toleranceAngle;
  }

  if (angleAtteint) {
    arreterMoteurs();

    pivotEnPause = true;
    instantPivot = temps;
  }

  return false;
}

void arreterParcours(const char* raison) {
  arreterMoteurs();

  motifArret = raison;
  Serial.println(motifArret);

  appState = ARRET_SECURITE;
}

void etatDemarrage(unsigned long temps) {
  
  static unsigned long tempsDebut = 0;

  if (firstTime) {
    firstTime = false;
    tempsDebut = temps;

    arreterMoteurs();
    afficherProgression(0.0, true);

    Serial.println("Etat : ATTENTE 3 SECONDES");
    return;
  }

  unsigned long tempsEcoule = temps - tempsDebut;

  afficherProgression(tempsEcoule / (float)attenteDepart);

  bool transitionDepart = tempsEcoule >= attenteDepart;

  if (transitionDepart) {
    firstTime = true;
    appState = SEGMENT_UN;
  }
}

void etatDistance(unsigned long, float objectifCm, Etat suivant) {
  

  if (firstTime) {
    firstTime = false;
    arreterMoteurs();

    bool transitionInvalide = !isfinite(objectifCm) || objectifCm <= 0.0;

    if (transitionInvalide) {
      firstTime = true;
      arreterParcours("Segment : distance invalide");
      return;
    }

    commencerSegment(vitesseAvance);
    return;
  }

  float parcoursCm = distanceParcourue();

  afficherProgression(parcoursCm / objectifCm);

  bool transitionSuivant = parcoursCm >= objectifCm;

  if (transitionSuivant) {
    arreterMoteurs();

    if (appState == SEGMENT_UN) {
      etapesTerminees = 1;
    } else {
      etapesTerminees = 3;
    }

    afficherProgression(1.0, true);

    firstTime = true;
    appState = suivant;
    return;
  }

  int vitesse = vitesseAvance;

  if (objectifCm - parcoursCm <= zoneRalentissement) {
    vitesse = vitesseApproche;
  }

  avancerDroit(vitesse);
}

void etatSegmentDeux(unsigned long) {
  
  static bool segmentCommence = false;

  if (firstTime) {
    firstTime = false;
    segmentCommence = false;
    sonarPret = false;

    arreterMoteurs();
    afficherProgression(0.0, true);

    Serial.println("Etat : SEGMENT 2");
    return;
  }

  if (!sonarPret) {
    arreterMoteurs();
    return;
  }

  bool transitionObstacle = distanceSonar <= distanceArret;

  if (transitionObstacle) {
    arreterMoteurs();

    bool arretPrecis = distanceSonar >= distanceArret - toleranceDistance && distanceSonar <= distanceArret + toleranceDistance;

    if (!arretPrecis) {
      firstTime = true;
      arreterParcours("Obstacle : arret hors tolerance");
      return;
    }

    etapesTerminees = 2;
    afficherProgression(1.0, true);

    firstTime = true;
    appState = PIVOT_DEUX;
    return;
  }

  int vitesse = vitesseAvance;

  if (distanceSonar - distanceArret <= zoneRalentissement) {
    vitesse = vitesseApproche;
  }

  if (!segmentCommence) {
    segmentCommence = true;
    longueurSegmentDeux = distanceSonar - distanceArret;

    commencerSegment(vitesse);
    return;
  }

  afficherProgression(distanceParcourue() / longueurSegmentDeux);
  avancerDroit(vitesse);
}

void etatPivot(unsigned long temps, int angleVoulu, Etat suivant) {
  
  static unsigned long tempsDebut = 0;

  bool transitionCapteur = !isfinite(gyro.getAngleZ());

  if (transitionCapteur) {
    firstTime = true;
    arreterParcours("Pivot : angle invalide");
    return;
  }

  if (firstTime) {
    firstTime = false;
    tempsDebut = temps;

    Serial.print("Pivot : cible = ");
    Serial.println(angleVoulu);

    pivoter(angleVoulu);
    return;
  }

  bool transitionDelai = temps - tempsDebut >= tempsMaxPivot;

  if (transitionDelai) {
    firstTime = true;

    if (appState == PIVOT_UN) {
      arreterParcours("Pivot 1 : temps maximum");
    } else if (appState == PIVOT_DEUX) {
      arreterParcours("Pivot 2 : temps maximum");
    } else {
      arreterParcours("Pivot final : temps maximum");
    }

    return;
  }

  bool transitionSuivant = pivotTermine(temps);

  if (transitionSuivant) {
    arreterMoteurs();

    firstTime = true;
    appState = suivant;
  }
}

void etatDemiTour(unsigned long temps) {
  etatPivot(temps, angleDemiTour, FIN_ALLER);
}

void etatFinAller(unsigned long temps) {
  

  if (firstTime) {
    firstTime = false;

    arreterMoteurs();
    clignoterFin(temps, true);
    return;
  }

  arreterMoteurs();
  clignoterFin(temps);
}

void etatArret() {
  

  arreterMoteurs();

  if (firstTime) {
    firstTime = false;

    anneau.setColor(10, 0, 0);
    anneau.show();

    Serial.println("Etat : ARRET SECURITE");
  }
}

void afficherNomEtat() {
  switch (appState) {
    case DEMARRAGE: Serial.print("ATTENTE"); break;
    case SEGMENT_UN: Serial.print("SEGMENT_1"); break;
    case PIVOT_UN: Serial.print("PIVOT_1"); break;
    case SEGMENT_DEUX: Serial.print("SEGMENT_2"); break;
    case PIVOT_DEUX: Serial.print("PIVOT_2"); break;
    case SEGMENT_TROIS: Serial.print("SEGMENT_3"); break;
    case DEMI_TOUR: Serial.print("PIVOT_180"); break;
    case FIN_ALLER: Serial.print("FIN"); break;
    case ARRET_SECURITE: Serial.print("ARRET_SECURITE"); break;
  }
}

void afficherMessages(unsigned long temps) {
  static unsigned long dernierTemps = 0;

  if (temps - dernierTemps < periodeMessages) {
    return;
  }

  dernierTemps = temps;

  Serial.print("Etat:");
  afficherNomEtat();

  Serial.print("\tDistanceEncodeurs:");
  Serial.print(distanceParcourue(), 1);

  Serial.print("cm\tSonar:");

  if (sonarPret) {
    Serial.print(distanceSonar, 1);
  } else {
    Serial.print("NON DISPONIBLE");
  }

  Serial.print("cm\tAngleZ:");
  Serial.print(gyro.getAngleZ(), 1);

  if (appState == ARRET_SECURITE) {
    Serial.print("\tArret: ");
    Serial.print(motifArret);
  }

  Serial.println("");
}

void stateManager(unsigned long temps) {
  switch (appState) {
    case DEMARRAGE:
      etatDemarrage(temps);
      break;

    case SEGMENT_UN:
      etatDistance(temps, distanceSegmentUn, PIVOT_UN);
      break;

    case PIVOT_UN:
      etatPivot(temps, premierAngle, SEGMENT_DEUX);
      break;

    case SEGMENT_DEUX:
      etatSegmentDeux(temps);
      break;

    case PIVOT_DEUX:
      etatPivot(temps, deuxiemeAngle, SEGMENT_TROIS);
      break;

    case SEGMENT_TROIS:
      etatDistance(temps, distanceSegmentTrois, DEMI_TOUR);
      break;

    case DEMI_TOUR:
      etatDemiTour(temps);
      break;

    case FIN_ALLER:
      etatFinAller(temps);
      break;

    case ARRET_SECURITE:
      etatArret();
      break;

    default:
      arreterMoteurs();
      break;
  }
}


void recommencer() {
  arreterMoteurs();
  appState = DEMARRAGE;
  firstTime = true;
  etapesTerminees = 0;
  sonarPret = false;
  pivotEnPause = false;
  debutRoueGauche = encoderLeft.getCurPos();
  debutRoueDroite = encoderRight.getCurPos();
}

void executer(unsigned long temps) {
  if (appState == SEGMENT_DEUX) {
    lireSonar(temps);
  }
  stateManager(millis());
}
}
#endif

