import asyncio
import json
import math
import re
from bleak import BleakClient, BleakScanner, BleakError

# UUID et envoi texte du client graphique du professeur.
CHARACTERISTIC_NOTIFY_UUID = "0000ffe2-0000-1000-8000-00805f9b34fb"
CHARACTERISTIC_WRITE_UUID = "0000ffe3-0000-1000-8000-00805f9b34fb"
MESSAGE_ATTENTE = "Etat : ATTENTE | C, GO, MAN ou STOP"
afficherMesures = False
nombreDecimal = r"-?\d+(?:\.\d+)?"
formatMesures = re.compile(
    r"Etat:(?:0|10|40|50|70|80|90) Angle:" + nombreDecimal
    + r" Position:-?\d+ Sonar:(?:NON DISPONIBLE|" + nombreDecimal
    + r") PWM_G:-?\d+ PWM_D:-?\d+"
)


def estTraceDuSuivi(ligne):
    if lireTelemetrie(ligne) is not None:
        return True
    return ligne == MESSAGE_ATTENTE or formatMesures.fullmatch(ligne) is not None


def lireTelemetrie(ligne):
    try:
        donnees = json.loads(ligne)
    except (ValueError, RecursionError):
        return None
    if not isinstance(donnees, dict):
        return None
    for nom in ["ts", "chrono"]:
        if type(donnees.get(nom)) is not int:
            return None
        if donnees[nom] < 0 or donnees[nom] > 4294967295:
            return None
    messageReconnu = False
    for nom in ["etat", "gz", "pwm", "capt", "cp"]:
        if nom in donnees:
            messageReconnu = True
    if not messageReconnu:
        return None
    if "etat" in donnees:
        if type(donnees["etat"]) is not int:
            return None
        if donnees["etat"] not in [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120]:
            return None
    if "gz" in donnees and donnees["gz"] is not None:
        if type(donnees["gz"]) not in [int, float]:
            return None
        try:
            if not math.isfinite(donnees["gz"]):
                return None
        except OverflowError:
            return None
    if "pwm" in donnees:
        if not isinstance(donnees["pwm"], dict):
            return None
        for cote in ["l", "r"]:
            if type(donnees["pwm"].get(cote)) is not int:
                return None
            if donnees["pwm"][cote] < -255 or donnees["pwm"][cote] > 255:
                return None
    if "capt" in donnees:
        if not isinstance(donnees["capt"], list) or len(donnees["capt"]) != 5:
            return None
        for valeur in donnees["capt"]:
            if type(valeur) is not int or valeur < 0 or valeur > 1000:
                return None
    if "cp" in donnees:
        if type(donnees["cp"]) is not int or donnees["cp"] < 1:
            return None
    return donnees


TAILLE_ENVOI = 20


def construireMessage(texte):
    commande = texte.strip()
    if not commande:
        return b""
    if len(commande) > 31 or any(ord(c) < 32 or ord(c) > 126 for c in commande):
        raise ValueError("Maximum 31 caracteres ASCII, sans retour a la ligne.")
    return commande.encode("ascii") + b"\n"


async def envoyerCommande(client, caracteristique, texte):
    message = construireMessage(texte)
    if not message:
        return
    proprietes = caracteristique.properties
    avecReponse = "write" in proprietes
    if not avecReponse and "write-without-response" not in proprietes:
        raise ValueError("Le module ne permet pas l'envoi sur cette caracteristique.")
    for debut in range(0, len(message), TAILLE_ENVOI):
        bloc = message[debut:debut + TAILLE_ENVOI]
        await client.write_gatt_char(caracteristique, bloc, response=avecReponse)
    print("Envoye :", texte.strip())


async def main():
    print("Projet de session final : mission complete en FSM et telemetrie JSON.")
    print("C calibre ; GO lance la mission ; STOP arrete et fige le chronometre.")
    print("MAN active WASD ; T freine ; E klaxonne ; p et l reglent vitesse et DEL. quit tente STOP puis deconnecte.")
    print("Recherche des robots Makeblock pendant 8 secondes...")
    appareils = await BleakScanner.discover(timeout=8)
    robots = [d for d in appareils if d.name and d.name.casefold().startswith("makeblock")]
    if not robots:
        print("Aucun robot trouve. Verifie son alimentation et son module Bluetooth.")
        return
    for numero, robot in enumerate(robots, start=1):
        print(f"{numero}. {robot.name} ({robot.address})")
    choix = await asyncio.to_thread(input, "Numero de TON robot, ou Entree pour annuler : ")
    if not choix.strip():
        return
    try:
        numero = int(choix)
    except ValueError:
        print("Numero invalide.")
        return
    if numero < 1 or numero > len(robots):
        print("Numero invalide.")
        return
    robot = robots[numero - 1]
    async with BleakClient(robot, timeout=15) as client:
        ecriture = client.services.get_characteristic(CHARACTERISTIC_WRITE_UUID)
        notifications = client.services.get_characteristic(CHARACTERISTIC_NOTIFY_UUID)
        if ecriture is None or notifications is None:
            print("Les caracteristiques du module Makeblock sont introuvables.")
            return
        traceRecue = asyncio.Event()
        tampon = ""
        ligneIgnoree = False

        def recevoir(_caracteristique, donnees):
            nonlocal tampon, ligneIgnoree
            tampon += donnees.decode("utf-8", errors="replace")
            while "\n" in tampon:
                ligne, tampon = tampon.split("\n", 1)
                if ligneIgnoree:
                    ligneIgnoree = False
                    continue
                ligne = ligne.removesuffix("\r")
                if lireTelemetrie(ligne) is not None:
                    traceRecue.set()
                    print(ligne, flush=True)
                elif estTraceDuSuivi(ligne):
                    traceRecue.set()
                    if afficherMesures or ligne == MESSAGE_ATTENTE:
                        print(ligne, flush=True)
                else:
                    print(ligne, flush=True)
            if len(tampon) > 1024:
                tampon = ""
                # Ne pas reconnaitre le suffixe d'une ligne tronquee.
                ligneIgnoree = True

        try:
            await client.start_notify(notifications, recevoir)
            try:
                await asyncio.wait_for(traceRecue.wait(), timeout=5)
            except asyncio.TimeoutError:
                print("Aucune trace compatible avec le projet de session. Aucune commande envoyee.")
                print("Verifie que robot_projet_session est televerse et que le module BLE est branche.")
                return
            print("Traces du projet recues. Commandes : C, GO, STOP ; quit pour quitter.")
            while client.is_connected:
                texte = await asyncio.to_thread(input, "Commande : ")
                if texte.strip() == "quit":
                    break
                if not client.is_connected:
                    print("Connexion perdue. Relance le script pour te reconnecter.")
                    break
                try:
                    await envoyerCommande(client, ecriture, texte)
                except ValueError as erreur:
                    print(erreur)
        except (EOFError, KeyboardInterrupt):
            print("Fin de la saisie.")
        finally:
            # Tenter l'arret avant la deconnexion du module BLE.
            if traceRecue.is_set() and client.is_connected:
                print("Sortie : tentative d'envoi de STOP.")
                try:
                    await asyncio.wait_for(envoyerCommande(client, ecriture, "STOP"), timeout=2)
                except (BleakError, OSError, ValueError) as erreur:
                    print("Envoi de STOP non confirme :", erreur)
    print("Deconnecte.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except (BleakError, OSError) as erreur:
        print("Erreur Bluetooth :", erreur)
    except (EOFError, KeyboardInterrupt):
        print("Fin du client.")
