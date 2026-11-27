# =============================================================================
# main.py  -  VARIANTE "CORRENTOMETRO + SONDA + SENSORE"  (BUOY_ID 3)
#             VERSIONE TEMPORIZZATA (spegnimento della Raspberry tramite Strato)
# =============================================================================
# Derivata dal main di Alfredo commentato (SCRIPT\SCRIPT_CORRENTOMETRO_SONDA_SENSORE\
# main.py.txt). Lettura degli strumenti, record JSON, salvataggio e invio sono
# IDENTICI all'originale. Cambia solo la gestione del tempo (sezioni
# "TEMPORIZZAZIONE STRATO" e main()):
#   - dopo la misura di ogni ora la Raspberry si spegne in modo pulito e la
#     Strato Pi Base le toglie corrente; la Strato la riaccende ANTICIPO_RISVEGLIO_S
#     secondi prima dell'ora successiva;
#   - alla riaccensione il programma aspetta che l'orologio sia sincronizzato,
#     aspetta lo scoccare dell'ora, misura, invia e rispegne;
#   - modem e sensori restano alimentati come prima (non li comanda la Strato);
#   - se qualcosa impedisce di spegnere in sicurezza (modulo Strato assente, ora
#     non affidabile, errore di scrittura, file MANUTENZIONE, finestra
#     ORE_SEMPRE_ACCESO) il programma resta acceso e misura ogni ora come
#     l'originale: il campionamento orario non dipende dalla temporizzazione.
# Requisiti, prova in ufficio e installazione: ..\LEGGIMI_codici.txt (cartella "Problema inverno 2026").
#
# Questo è il programma che gira DA SOLO sulla stazione: parte ad ogni accensione
# o riavvio (servizio systemd) e non si ferma mai. Non va lanciato a mano mentre
# il servizio è attivo: gli script di test usano la stessa porta seriale, quindi
# prima si ferma il servizio (sudo systemctl stop <nome>.service).
#
# COSA FA, IN SINTESI (descrizione dell'originale; per i tempi vedi sopra)
#   1. Appena parte esegue subito un ciclo di misura, poi ne esegue uno ogni ora,
#      allo scoccare dell'ora (13:00, 14:00, ...).
#   2. In ogni ciclo legge tre strumenti, uno dopo l'altro:
#        - sonda multiparametrica Rika RK500-09   (Modbus RTU su RS485, ID 6)
#            -> temperatura, conducibilità, ossigeno, salinità, torbidità
#        - sensore di torbidità Rika RK500-07     (Modbus RTU su RS485, ID 8)
#            -> torbidità (NTU), più precisa di quella della sonda
#        - correntometro Aanderaa 4420            (seriale RS232 via adattatore USB)
#            -> velocità e direzione della corrente, assetto (inclinazione, bussola)
#   3. Moltiplica i valori della sonda e del sensore per i fattori di calibrazione.
#   4. Costruisce un record JSON, lo salva in locale (logs.json) e lo invia con una
#      POST HTTP al server (ENDPOINT_API). Se l'invio non riesce, il record viene
#      messo da parte in unsent_logs.json e rinviato insieme al successivo.
#
# FILE CHE CREA (nella stessa cartella di main.py)
#   system.log        messaggi di funzionamento ed errori (quelli che si vedono anche con journalctl)
#   logs.json         archivio locale di tutti i record, uno per riga (non viene mai svuotato)
#   unsent_logs.json  coda dei record non ancora arrivati al server (massimo gli ultimi 1000)
#   stato_temporizzazione.json  ultima ora misurata e ultimo spegnimento programmato (solo versione temporizzata)
#
# Le altre due cartelle (SCRIPT_SONDA_SENSORE, SCRIPT_SONDA) contengono lo stesso
# programma con meno strumenti collegati.
# =============================================================================

import time            # pause (sleep) e misura dei tempi di attesa
import json            # lettura/scrittura dei file .json e costruzione del record da inviare
import os              # gestione dei percorsi dei file
import math            # (temporizzazione) arrotondamento all'inizio dell'ora
import subprocess      # (temporizzazione) timedatectl e systemctl poweroff
import logging         # messaggi di log, scritti su system.log e a video (journal di systemd)
import requests        # invio HTTP (POST) dei dati al server
import re              # espressioni regolari: servono a estrarre i numeri dalla riga di testo del correntometro
import serial          # pyserial: porta seriale "semplice", usata solo per il correntometro (la sonda usa pymodbus)
from datetime import datetime, timedelta   # data/ora del record e calcolo dell'ora successiva
from pymodbus.client import ModbusSerialClient   # client Modbus RTU su seriale (sonda ID 6 e sensore ID 8)
from pymodbus.constants import Endian            # ordine dei byte/word per decodificare il float del sensore ID 8
# Import necessario per la decodifica del sensore ID 8
from pymodbus.payload import BinaryPayloadDecoder   # trasforma 2 registri da 16 bit in un numero float a 32 bit

# --- CONFIGURAZIONE PERCORSI ---
# Cartella in cui si trova main.py. I file di log vengono creati qui, anche se il
# programma viene avviato da un'altra cartella (come fa systemd).
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# --- CONFIGURAZIONE HARDWARE ---
PORT_MODBUS = "/dev/serial0"    # porta seriale della StratoPi collegata al bus RS485: su questo unico bus stanno sia la sonda sia il sensore di torbidità
PORT_CORRENTOMETRO = "/dev/ttyUSB0"   # adattatore RS232->USB del correntometro (il numero può cambiare se si collegano altri adattatori USB)
BAUD_MODBUS = 9600              # velocità del bus RS485 (9600 baud, 8 bit, nessuna parità, 1 stop: impostazione di fabbrica Rika)
BAUD_CORRENTOMETRO = 9600       # velocità seriale del correntometro
SONDA_ID = 6                    # indirizzo Modbus (slave ID) della sonda multiparametrica sul bus
NEW_SENSOR_ID = 8 # ID del sensore di torbidità 10NTU   (indirizzo Modbus del RK500-07 sullo stesso bus)
BUOY_ID = 3                     # numero della stazione sulla piattaforma web: va cambiato quando si copia lo script su un'altra stazione

# --- CONFIGURAZIONE LOGICA DATI RELATIVI ALLA TORBIDITA' ---
# Sulla piattaforma ci sono due campi: 'turbidity_units' e 'chlorophyll'. La clorofilla
# non viene misurata in nessuna stazione, quindi il campo 'chlorophyll' è stato "riciclato"
# per trasportare la SECONDA misura di torbidità (quella dell'altro strumento).
# Questo interruttore decide quale strumento finisce in quale campo; serve per
# promuovere la sonda a torbidità "ufficiale" se il sensore ID 8 si guasta (o viceversa).
# False: Sensore singolo su Piattaforma WEB ID 8 -> 'turbidity_units' | ID 6 -> 'chlorophyll'
# True: Sensore sonda su Piattaforma WEB ID 6 -> 'turbidity_units' | ID 8 -> 'chlorophyll'
SWAP_TURBIDITY_DATA = False

# --- CONFIGURAZIONE ORIENTAMENTO CORRENTOMETRO --- True=sottosopra | False=montaggio standard
# Il primo montaggio del correntometro è stato fatto capovolto. Con True il programma
# corregge i segni dei valori (vedi read_correntometro_data) senza dover rimontare lo strumento.
UPSIDE_DOWN_MOUNT = False

# --- CONFIGURAZIONE SONDA ATTIVA ---
# Esistono due generazioni di sonda RK500-09 che hanno i registri Modbus in posti diversi.
# Qui si sceglie quale è installata sulla stazione.
ACTIVE_PROBE_MODEL = "MODELLO_A"

# Per ogni modello:
#   "count" = quanti registri leggere partendo dal registro 0 (una sola richiesta Modbus)
#   "map"   = in quale posizione della lista letta si trova ciascun parametro
#             (la posizione coincide con il numero di registro, dato che si parte da 0)
# MODELLO_A = sonda "nuova" (44 registri, salinità al registro 42, nessuna clorofilla)
# MODELLO_B = sonda "vecchia" (34 registri, salinità al registro 14, clorofilla al 32)
# ATTENZIONE: nella tabella del Manuale Step-By-Step (par. 3.3.1) le colonne "Modello A" e
# "Modello B" sono scritte al contrario rispetto a questo codice (lì A = salinità al 14).
# Per capire di che modello è una sonda: lanciare diagnostica_rika.py e vedere in quale registro
# compare il valore di salinità (14 -> MODELLO_B, 42 -> MODELLO_A secondo la convenzione di questo codice).
PROBE_CONFIGS = {
    "MODELLO_A": {
        "count": 44,
        "map": {
            "temp": 0, "cond": 6, "ox": 12, "sal": 42, "turb": 16, "cloro": None
        }
    },
    "MODELLO_B": {
        "count": 34,
        "map": {
            "temp": 0, "cond": 6, "ox": 12, "sal": 14, "turb": 16, "cloro": 32
        }
    }
}

# --- CONFIGURAZIONE CALIBRAZIONE ---
# Fattori moltiplicativi applicati al valore letto:  valore inviato = valore letto x fattore.
# 1.0 = nessuna correzione. I fattori si ricavano confrontando le letture della stazione con
# quelle di Enviro Consult (strumenti professionali): vedi script_calibrazione.py, che
# stampa/salva i valori GREZZI proprio a questo scopo. Ogni stazione ha i suoi fattori.
CALIB_TEMP_MULT        = 1.0      # temperatura
CALIB_COND_MULT        = 4.13     # conducibilità elettrica
CALIB_Ox_MULT          = 0.69     # ossigeno disciolto
CALIB_SAL_MULT         = 1.04     # salinità
CALIB_TORB_SONDA_MULT  = 0.5      # torbidità letta dalla SONDA (ID 6)
CALIB_TORB_SENSORE     = 1.0      # torbidità letta dal SENSORE dedicato (ID 8)

# --- CONFIGURAZIONE RETRY MODBUS ---
# Se uno strumento non risponde, la lettura viene ripetuta fino a MAX_RETRIES volte
# (indipendentemente per sonda e per sensore) aspettando RETRY_DELAY secondi tra i tentativi.
# Con 60 tentativi uno strumento muto fa perdere parecchi minuti al ciclo.
MAX_RETRIES = 60
RETRY_DELAY = 1  # secondi tra un tentativo e l'altro

# --- CONFIGURAZIONE INVIO & LOG ---
ENDPOINT_API = 'http://85.235.148.7:5000/addBuoyLog'     # indirizzo del server che riceve i dati (POST con una lista JSON di record)
UNSENT_LOGS_FILE = os.path.join(BASE_DIR, "unsent_logs.json")   # coda dei record non ancora consegnati
LOG_FILE = os.path.join(BASE_DIR, "logs.json")                  # archivio locale di tutti i record
MAX_BUFFER_SIZE = 1     # quanti record accumulare prima di inviare; con 1 si invia subito dopo ogni ciclo

# --- CONFIGURAZIONE TEMPORIZZAZIONE STRATO (risparmio energetico) ---
# Tra una misura e l'altra la Strato Pi Base toglie corrente alla Raspberry e la
# riaccende poco prima dell'ora successiva. Con la Raspberry spenta la stazione
# consuma circa 3,5-4 W in meno (stima dal datasheet Strato: 320 mA a 12 V).
TEMPORIZZAZIONE_ATTIVA = True   # False = comportamento originale (sempre acceso)
STRATO_SYSFS = "/sys/class/stratopi"   # interfaccia del modulo kernel Sfera Labs "stratopi"
PERIODO_S = 3600                # periodo di campionamento in secondi: 3600 = una misura all'ora, allo scoccare dell'ora
ANTICIPO_RISVEGLIO_S = 180      # la Raspberry deve essere avviata, con l'ora sincronizzata, questi secondi PRIMA dell'ora.
                                # Copre avvio del sistema + sincronizzazione NTP: si regola con i tempi misurati
                                # da test_temporizzazione_strato.py (colonne "script", "sync", "margine")
ATTESA_SPEGNIMENTO_S = 30       # secondi tra la richiesta di spegnimento e il taglio della corrente (la Raspberry si spegne in ~10-15 s)
SPENTO_MIN_S = 120              # se lo spegnimento durerebbe meno di così non conviene: si resta accesi fino all'ora
SPENTO_MAX_S = 3600             # limite di sicurezza: qualunque cosa succeda, la Raspberry si riaccende entro un'ora
FINESTRA_ATTESA_ORA_S = 600     # all'avvio: se mancano meno di 10 minuti all'ora si aspetta l'ora; altrimenti si misura
                                # subito come il main originale (es. dopo un ritorno della corrente a metà ora)
ATTESA_SYNC_MAX_S = 120         # all'avvio: secondi massimi di attesa della sincronizzazione NTP (il modem resta acceso)
ACCETTA_RTC = True              # se NTP non arriva ma c'è un RTC (/dev/rtc0, quello della Strato) l'ora si considera buona
ORE_SEMPRE_ACCESO = (12,)       # dopo la misura di queste ore la Raspberry resta accesa fino alla misura successiva:
                                # finestra giornaliera per collegarsi da remoto (Raspberry Pi Connect). () = nessuna
FILE_MANUTENZIONE = os.path.join(BASE_DIR, "MANUTENZIONE")   # se esiste, la Raspberry non si spegne (touch MANUTENZIONE / rm MANUTENZIONE)
STATO_TEMPORIZZAZIONE_FILE = os.path.join(BASE_DIR, "stato_temporizzazione.json")
MODALITA_PROVA = False          # True solo per la prova in ufficio: nessuno strumento letto, nessun invio al server,
                                # record segnaposto solo in logs.json. Tutto il resto (orologio, Strato, spegnimento) è reale.

# Configura i messaggi di log: livello INFO, con data/ora, severità e testo.
# Vengono scritti sia nel file system.log sia a video (StreamHandler): è questo
# secondo canale che compare in "journalctl -u <nome>.service".
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s',
    handlers=[logging.FileHandler(os.path.join(BASE_DIR, "system.log")), logging.StreamHandler()]
)

# --- FUNZIONI CORRENTOMETRO (INVARIATE) ---

def get_num_correntometro(text, label, divisor=1.0):
    # Il correntometro risponde con UNA riga di testo che contiene coppie
    # "etichetta  valore", ad esempio (esempio indicativo):
    #     MEASUREMENT ... East(cm/s)  -3.2  North(cm/s)  5.1  Abs Speed(cm/s)  6.0 ...
    # Questa funzione cerca l'etichetta (label) nel testo e restituisce il numero che la segue,
    # diviso per 'divisor' (100 serve a passare da cm/s a m/s) e arrotondato a 3 decimali.
    # Se l'etichetta non c'è o il numero non è leggibile restituisce 0.000.
    try:
        # re.escape: tratta parentesi e simboli dell'etichetta come testo normale.
        # \s+ = uno o più spazi/tab; ([-+]?[\d.]+) = numero con segno e punto decimale opzionali.
        pattern = rf"{re.escape(label)}\s+([-+]?[\d.]+)"
        match = re.search(pattern, text)
        if match:
            val = float(match.group(1)) / divisor
            return round(val, 3)
        return 0.000
    except Exception: return 0.000

def read_correntometro_data():
    # Esegue UNA misura completa del correntometro e restituisce un dizionario con 8 valori.
    # Se qualcosa non va (porta assente, nessuna risposta entro 120 s, errore) restituisce
    # tutti zeri: attenzione, uno zero qui è indistinguibile da "acqua ferma" e nel campo
    # 'error' del record non compare nessun avviso (la versione FIX_ROBUSTEZZA lo segnala).
    default_correntometro = {
        "velocity_east(m/s)": 0.000, "velocity_north(m/s)": 0.000, "velocity_up(m/s)": 0.000,
        "speed(m/s)": 0.000, "direction(deg)": 0.000, "heading(deg)": 0.000,
        "pitch(deg)": 0.000, "roll(deg)": 0.000
    }
    try:
        # xonxoff=True: controllo di flusso software XON/XOFF, richiesto dal correntometro.
        # timeout=2: ogni lettura di riga aspetta al massimo 2 secondi.
        # Il blocco "with" chiude la porta da solo alla fine, qualunque cosa succeda.
        with serial.Serial(PORT_CORRENTOMETRO, BAUD_CORRENTOMETRO, xonxoff=True, timeout=2) as ser:
            # 1) Risveglio: tra una misura e l'altra il sensore dorme per risparmiare energia.
            #    Un qualsiasi carattere (qui "invio") lo sveglia; si aspetta 5 s che sia pronto.
            ser.write(b'\r\n')
            time.sleep(5)
            # 2) "Do Stop" ferma eventuali misure già in corso, così si parte da uno stato pulito.
            ser.write(b'Do Stop\r\n')
            time.sleep(0.5)
            # 3) Si butta via tutto ciò che il sensore ha scritto finora (saluti, vecchi dati).
            ser.reset_input_buffer()
            # 4) "Do Start" avvia la misura: il sensore emette i ping, calcola e poi stampa
            #    una riga che contiene la parola MEASUREMENT (ci mette circa 30-40 secondi).
            ser.write(b'Do Start\r\n')
            start_time = time.time()
            data_line = ""
            # 5) Attesa della riga: si controlla ogni 0,5 s per al massimo 120 secondi.
            while (time.time() - start_time) < 120:
                if ser.in_waiting > 0:        # ci sono byte in arrivo dal sensore?
                    line = ser.readline().decode('utf-8', errors='replace').strip()
                    if "MEASUREMENT" in line:  # è la riga con i dati, non un messaggio di servizio
                        data_line = line
                        ser.write(b'Do Stop\r\n')   # misura ottenuta: si ferma il sensore
                        break
                time.sleep(0.5)
            if data_line:
                # 6) Estrazione dei valori grezzi dalla riga di testo.
                #    East/North sono in cm/s -> /100 per avere m/s.
                raw_e = get_num_correntometro(data_line, 'East(cm/s)', 100)     # componente verso Est
                raw_n = get_num_correntometro(data_line, 'North(cm/s)', 100)    # componente verso Nord
                raw_d = get_num_correntometro(data_line, 'Direction(Deg.M)')    # direzione della corrente (gradi, nord magnetico)
                raw_tx = get_num_correntometro(data_line, 'Tilt X(Deg)')        # inclinazione asse X dello strumento
                raw_ty = get_num_correntometro(data_line, 'Tilt Y(Deg)')        # inclinazione asse Y dello strumento
                # 7) Correzione per montaggio capovolto: lo strumento "vede" il mondo specchiato,
                #    quindi si inverte il segno di Est, di inclinazioni (pitch/roll) e si
                #    specchia la direzione (360 - d). Nord e heading restano invariati.
                if UPSIDE_DOWN_MOUNT:
                    east, direction, pitch, roll = -raw_e, (360.0 - raw_d) % 360.0, -raw_tx, -raw_ty
                else:
                    east, direction, pitch, roll = raw_e, raw_d, raw_tx, raw_ty
                # 8) Dizionario finale (nomi e unità sono quelli attesi dalla piattaforma).
                #    velocity_up è fissa a 0: il sensore misura solo la corrente orizzontale.
                return {
                    "velocity_east(m/s)": round(east, 3), "velocity_north(m/s)": raw_n,
                    "velocity_up(m/s)": 0.000, "speed(m/s)": get_num_correntometro(data_line, 'Abs Speed(cm/s)', 100),
                    "direction(deg)": round(direction, 3), "heading(deg)": get_num_correntometro(data_line, 'Heading(Deg.M)'),
                    "pitch(deg)": round(pitch, 3), "roll(deg)": round(roll, 3)
                }
        # Si arriva qui se la riga MEASUREMENT non è mai arrivata (timeout di 120 s).
        return default_correntometro
    except Exception as e:
        logging.error(f"Errore Correntometro: {e}")
        return default_correntometro

# --- FUNZIONI MODBUS ---
# Il bus RS485 funziona a "domanda e risposta": il programma (master) interroga un
# dispositivo alla volta indicandone l'indirizzo (slave ID) e il dispositivo risponde.

def _reset_serial_buffer(client):
    """Svuota il buffer di ingresso della seriale, se accessibile."""
    # Scopo: eliminare byte "vecchi" (ad esempio la risposta tardiva di un tentativo
    # precedente) che farebbero sembrare sbagliata la risposta nuova.
    # client.socket è l'oggetto pyserial sottostante; se non esiste non si fa nulla.
    try:
        if getattr(client, "socket", None):
            client.socket.reset_input_buffer()
    except Exception:
        pass

def wake_up_probe(client):
    """
    'Sveglia' la sonda con una micro-read (1 registro) prima della lettura completa.
    Non è un tentativo di retry: serve solo a stabilizzare il bus e la sonda.
    Non blocca in caso di errore.
    """
    try:
        if not client.connected:
            client.connect()          # riapre la porta seriale (viene chiusa a fine ciclo)
            time.sleep(0.3)           # piccola pausa per lasciare stabilizzare la linea
        _reset_serial_buffer(client)
        # Lettura "a vuoto" di un solo registro: la risposta non interessa, serve solo
        # a far partire la comunicazione. Gli errori vengono ignorati di proposito.
        client.read_holding_registers(address=0x0000, count=1, slave=SONDA_ID)
    except Exception as e:
        logging.debug(f"Wake-up sonda non riuscito (non bloccante): {e}")
    time.sleep(0.3)

def read_sonda_with_retry(client, conf, retries=MAX_RETRIES, delay=RETRY_DELAY):
    """
    Legge i registri della sonda multiparametrica (ID 6) con retry.
    Ritorna (registers, "") in caso di successo, (None, msg_errore) in caso di fallimento.
    """
    last_err = ""     # ultimo messaggio di errore, riportato se tutti i tentativi falliscono
    for attempt in range(1, retries + 1):
        try:
            if not client.connected:
                client.connect()
                time.sleep(0.3)
            _reset_serial_buffer(client)
            # Modbus "Read Holding Registers" (funzione 03): legge conf["count"] registri
            # consecutivi a partire dal registro 0 della sonda con indirizzo SONDA_ID.
            # Ogni registro è un numero intero a 16 bit.
            response = client.read_holding_registers(
                address=0x0000, count=conf["count"], slave=SONDA_ID
            )
            # pymodbus NON lancia eccezioni se la sonda tace: restituisce un oggetto "errore",
            # riconoscibile con isError().
            if not response.isError():
                if attempt > 1:
                    logging.info(f"Sonda ID {SONDA_ID}: lettura OK al tentativo {attempt}/{retries}")
                return response.registers, ""      # lista di interi: registers[6] = registro 6, ecc.
            last_err = str(response)
            logging.warning(f"Sonda ID {SONDA_ID} tentativo {attempt}/{retries} fallito: {last_err}")
        except Exception as e:
            last_err = str(e)
            logging.warning(f"Sonda ID {SONDA_ID} tentativo {attempt}/{retries} eccezione: {last_err}")
        time.sleep(delay)    # pausa prima di riprovare
    err = f"Modbus ID {SONDA_ID}: nessuna risposta dopo {retries} tentativi ({last_err})"
    logging.error(err)
    return None, err

def read_new_sensor_with_retry(client, retries=MAX_RETRIES, delay=RETRY_DELAY):
    """
    Legge il sensore di torbidità 10NTU (ID 8) con retry.
    Ritorna (valore_float, "") in caso di successo, (None, msg_errore) in caso di fallimento.
    """
    last_err = ""
    for attempt in range(1, retries + 1):
        try:
            if not client.connected:
                client.connect()
                time.sleep(0.3)
            _reset_serial_buffer(client)
            # A differenza della sonda, questo sensore fornisce la torbidità già in NTU
            # come numero a virgola mobile a 32 bit, che occupa 2 registri da 16 bit
            # consecutivi (registri 0 e 1): per questo count=2.
            response = client.read_holding_registers(address=0, count=2, slave=NEW_SENSOR_ID)
            if not response.isError():
                # I 2 registri (4 byte) vanno ricomposti in un float IEEE 754.
                # Endian.Big sia per i byte sia per le word = ordine "naturale" del sensore.
                # Con un ordine sbagliato si otterrebbero numeri senza senso.
                decoder = BinaryPayloadDecoder.fromRegisters(
                    response.registers, byteorder=Endian.Big, wordorder=Endian.Big
                )
                if attempt > 1:
                    logging.info(f"Sensore ID {NEW_SENSOR_ID}: lettura OK al tentativo {attempt}/{retries}")
                # NOTA: se il sensore risponde con registri non validi (es. 0xFFFF 0xFFFF) il
                # risultato è NaN e passa come lettura "buona". Un NaN nel record impedisce poi
                # l'invio (JSON non valido): la versione FIX_ROBUSTEZZA gestisce questo caso.
                return float(decoder.decode_32bit_float()), ""
            last_err = str(response)
            logging.warning(f"Sensore ID {NEW_SENSOR_ID} tentativo {attempt}/{retries} fallito: {last_err}")
        except Exception as e:
            last_err = str(e)
            logging.warning(f"Sensore ID {NEW_SENSOR_ID} tentativo {attempt}/{retries} eccezione: {last_err}")
        time.sleep(delay)
    err = f"Modbus ID {NEW_SENSOR_ID}: nessuna risposta dopo {retries} tentativi ({last_err})"
    logging.error(err)
    return None, err

def get_probe_data(client):
    """
    Legge la sonda ID 6 e il sensore ID 8 in modo INDIPENDENTE.
    Un fallimento su un dispositivo non azzera i dati dell'altro:
    i campi del dispositivo in errore restano a -1.0, gli altri hanno il valore reale.
    """
    # Valore "segnaposto": -1.0 significa "misura non disponibile" (nessun parametro reale è negativo).
    default_probe = {
        "temperature": -1.0, "electrical_conductivity": -1.0, "dissolved_oxygen": -1.0,
        "salinity": -1.0, "turbidity_units": -1.0, "chlorophyll": -1.0
    }
    conf = PROBE_CONFIGS.get(ACTIVE_PROBE_MODEL)
    if conf is None:
        # ACTIVE_PROBE_MODEL scritto male: si esce subito segnalando l'errore.
        err = f"Modello sonda non configurato: {ACTIVE_PROBE_MODEL}"
        logging.error(err)
        return default_probe, err

    errors = []                  # messaggi d'errore raccolti, finiranno nel campo "error" del record
    data = dict(default_probe)   # copia da riempire con i valori reali

    # 0. Sveglia della sonda (non bloccante)
    wake_up_probe(client)

    # 1. Lettura sonda multiparametrica ID 6 con retry
    regs, sonda_err = read_sonda_with_retry(client, conf)
    val_s6 = -1.0  # valore turbidità/clorofilla dalla sonda
    if regs is not None:
        m = conf["map"]     # posizioni dei parametri per il modello di sonda in uso
        try:
            # La sonda restituisce numeri interi: la virgola va rimessa dividendo.
            # Poi si applica il fattore di calibrazione e si arrotonda a 2 decimali.
            #   temperatura: registro/10  -> °C        (es. 171 -> 17.1 °C)
            #   conducibilità: registro   -> µS/cm     (nessuna divisione)
            #   ossigeno: registro/100    -> mg/L      (es. 942 -> 9.42 mg/L)
            #   salinità: registro/10     -> PSU       (es. 731 -> 73.1 PSU)
            data["temperature"]             = round((regs[m["temp"]] / 10) * CALIB_TEMP_MULT, 2)
            data["electrical_conductivity"] = round(regs[m["cond"]] * CALIB_COND_MULT, 2)
            data["dissolved_oxygen"]        = round((regs[m["ox"]] / 100) * CALIB_Ox_MULT, 2)
            data["salinity"]                = round((regs[m["sal"]] / 10) * CALIB_SAL_MULT, 2)
            # Torbidità della sonda: registro/10 -> NTU. Non viene messa subito nel record:
            # viene tenuta in val_s6 e assegnata più sotto in base a SWAP_TURBIDITY_DATA.
            raw_turb_sonda = (regs[m["turb"]] / 10) if m["turb"] is not None else 0.0
            val_s6 = round(raw_turb_sonda * CALIB_TORB_SONDA_MULT, 2)
        except Exception as e:
            err = f"Errore decodifica registri sonda ID {SONDA_ID}: {e}"
            logging.error(err)
            errors.append(err)
            # Se la decodifica fallisce, riazzero i campi della sonda
            for k in ("temperature", "electrical_conductivity", "dissolved_oxygen", "salinity"):
                data[k] = -1.0
            val_s6 = -1.0
    else:
        # La sonda non ha mai risposto: i suoi campi restano a -1.0 e l'errore va nel record.
        errors.append(sonda_err)

    # Pausa tra le due letture Modbus
    time.sleep(0.2)

    # 2. Lettura sensore torbidità 10NTU ID 8 con retry
    val_id8_raw, sensor_err = read_new_sensor_with_retry(client)
    if val_id8_raw is not None:
        val_id8 = round(val_id8_raw * CALIB_TORB_SENSORE, 2)    # NTU x fattore di calibrazione
    else:
        val_id8 = -1.0
        errors.append(sensor_err)

    # 3. Assegnazione turbidity_units / chlorophyll in base allo SWAP
    if not SWAP_TURBIDITY_DATA:
        # ID 8 -> turbidity_units | ID 6 -> chlorophyll
        data["turbidity_units"] = val_id8
        data["chlorophyll"]     = val_s6
    else:
        # ID 6 -> turbidity_units | ID 8 -> chlorophyll
        data["turbidity_units"] = val_s6
        data["chlorophyll"]     = val_id8

    # Più errori (sonda e sensore) vengono uniti in un'unica stringa separata da " | ";
    # stringa vuota = tutto regolare.
    error_msg = " | ".join(errors) if errors else ""
    return data, error_msg

# --- GESTIONE INVIO E FILE (INVARIATA) ---

def initialize_files():
    # Alla partenza crea la coda dei record non inviati (lista JSON vuota) se non esiste ancora.
    if not os.path.exists(UNSENT_LOGS_FILE):
        with open(UNSENT_LOGS_FILE, "w") as f: json.dump([], f)

def save_unsent_logs(logs):
    # Aggiunge i record non consegnati in coda al file unsent_logs.json.
    # Tiene solo gli ultimi 1000 (existing[-1000:]): a un record l'ora sono circa 41 giorni
    # di autonomia, poi i più vecchi vengono scartati. Gli errori di scrittura sono ignorati.
    try:
        existing = []
        if os.path.exists(UNSENT_LOGS_FILE):
            with open(UNSENT_LOGS_FILE, "r") as f:
                try: existing = json.load(f)
                except: existing = []       # file illeggibile/corrotto: si riparte da una coda vuota
        existing.extend(logs)
        with open(UNSENT_LOGS_FILE, "w") as f: json.dump(existing[-1000:], f, indent=4)
    except Exception: pass

def load_unsent_logs():
    # Legge la coda dei record arretrati e SVUOTA subito il file. Chi la chiama deve quindi
    # rimetterli in coda (save_unsent_logs) se l'invio fallisce, altrimenti andrebbero persi.
    try:
        if os.path.exists(UNSENT_LOGS_FILE):
            with open(UNSENT_LOGS_FILE, "r") as f: logs = json.load(f)
            with open(UNSENT_LOGS_FILE, "w") as f: json.dump([], f)
            return logs
        return []
    except: return []

def wait_until_next_hour():
    # (Versione temporizzata: non più usata, sostituita da dormi_fino_a(); lasciata com'era.)
    # Dorme fino al prossimo "minuto zero" (es. alle 14:20 aspetta fino alle 15:00:00).
    # Calcolare il tempo mancante, invece di fare sleep(3600), evita che la durata della
    # misura (che qui può arrivare a qualche minuto) sposti l'orario dei cicli nel tempo.
    now = datetime.now()
    next_hour = (now + timedelta(hours=1)).replace(minute=0, second=0, microsecond=0)
    time.sleep((next_hour - now).total_seconds())

# --- TEMPORIZZAZIONE STRATO ---
# Funzioni aggiunte per la versione temporizzata. Tutte le funzioni sopra (strumenti,
# file, invio) sono quelle dell'originale, non modificate.

class StratoPi:
    """
    Comandi alla Strato Pi Base attraverso il modulo kernel Sfera Labs "stratopi"
    (file in /sys/class/stratopi/power/):
      down_delay    secondi tra l'avvio del ciclo e il taglio della corrente (fabbrica 60)
      off_time      secondi senza corrente prima della riaccensione (fabbrica 5, massimo 99999)
      down_enabled  scrivendo 1 il ciclo parte (è la linea ShutdownEnable, GPIO16)
    I due tempi non sono permanenti (tornano ai valori di fabbrica quando la Strato perde
    l'alimentazione): per questo si scrivono prima di ogni spegnimento. Non vanno mai
    salvati in memoria permanente (XCCS), che sopporta solo 100.000 scritture.
    """
    def __init__(self, base=None):
        self.cartella = os.path.join(base or STRATO_SYSFS, "power")

    def disponibile(self):
        return os.path.isfile(os.path.join(self.cartella, "off_time"))

    def _leggi(self, nome):
        with open(os.path.join(self.cartella, nome)) as f:
            return f.read().strip()

    def _scrivi(self, nome, valore):
        with open(os.path.join(self.cartella, nome), "w") as f:
            f.write(str(valore))

    def parametri(self):
        try:
            return {n: self._leggi(n) for n in ("down_enabled", "down_delay", "off_time")}
        except Exception as e:
            return f"illeggibili ({e})"

    def programma(self, attesa_s, spento_s):
        # Scrive i due tempi e li rilegge: se la Strato non li ha presi solleva un errore
        # e il chiamante NON avvia lo spegnimento.
        self._scrivi("down_delay", attesa_s)
        self._scrivi("off_time", spento_s)
        letti = (int(self._leggi("down_delay")), int(self._leggi("off_time")))
        if letti != (attesa_s, spento_s):
            raise RuntimeError(f"la Strato ha riletto {letti} invece di {(attesa_s, spento_s)}")

    def avvia_ciclo(self):
        self._scrivi("down_enabled", 1)


def hms(t):
    # epoch -> "HH:MM:SS" in ora locale (solo per i messaggi)
    return "-" if t is None else datetime.fromtimestamp(t).strftime('%H:%M:%S')


def uptime_s():
    # Secondi dall'avvio del kernel: non dipendono dall'orologio, servono a misurare i tempi di avvio.
    try:
        with open("/proc/uptime") as f:
            return float(f.read().split()[0])
    except Exception:
        return None


def ntp_sincronizzato():
    # True se systemd-timesyncd dichiara l'orologio sincronizzato (NTP via modem).
    try:
        r = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"],
                           capture_output=True, text=True, timeout=5)
        return r.stdout.strip() == "yes"
    except Exception:
        return False


def attendi_ora_affidabile(max_s):
    # La Raspberry 4 non ha un orologio suo: senza RTC configurato, alla riaccensione l'ora
    # è quella salvata allo spegnimento (fake-hwclock) finché non arriva NTP. Con l'ora
    # sbagliata si misurerebbe all'ora sbagliata e si programmerebbe male lo spegnimento,
    # quindi prima di tutto si aspetta la sincronizzazione.
    # Ritorna "NTP", "RTC" (NTP non arrivato ma RTC presente) oppure None (ora non affidabile).
    limite = time.monotonic() + max_s
    while True:
        if ntp_sincronizzato():
            return "NTP"
        if time.monotonic() >= limite:
            break
        time.sleep(2)
    if ACCETTA_RTC and os.path.exists("/dev/rtc0"):
        return "RTC"
    return None


def dormi_fino_a(t_obiettivo):
    # Come time.sleep(t_obiettivo - adesso), ma a tratti di 30 s: se nel frattempo NTP
    # corregge l'orologio, l'attesa si accorcia o si allunga di conseguenza.
    while True:
        resto = t_obiettivo - time.time()
        if resto <= 0:
            return
        time.sleep(min(resto, 30))


def inizio_periodo(t):
    # Inizio del periodo che contiene t (con PERIODO_S = 3600: l'ora "piena").
    # Calcolato sull'epoch: con periodi che dividono l'ora coincide con :00 anche in ora
    # locale, ora legale compresa (l'Italia ha fusi orari a ore intere).
    return math.floor(t / PERIODO_S) * PERIODO_S


def periodo_da_misurare(t, ultimo_campione):
    # Quale ora misurare adesso. Ritorna l'inizio di quell'ora (epoch) oppure None.
    #  - manca poco all'ora successiva (es. risveglio programmato alle 14:57) -> quell'ora:
    #    il chiamante aspetta che scocchi;
    #  - l'ora corrente non è ancora stata misurata -> l'ora corrente: si misura subito
    #    (come l'originale all'avvio, es. dopo un ritorno della corrente a metà ora);
    #  - altrimenti None: l'ora corrente è già misurata (es. riavvio del servizio dopo la misura).
    corrente = inizio_periodo(t)
    prossimo = corrente + PERIODO_S
    if prossimo - t <= FINESTRA_ATTESA_ORA_S:
        return prossimo
    if ultimo_campione != corrente:
        return corrente
    return None


def calcola_spento(t):
    # Secondi di spegnimento perché la Raspberry riparta ANTICIPO_RISVEGLIO_S prima della
    # prossima ora, tenendo conto dei ATTESA_SPEGNIMENTO_S che passano prima del taglio.
    # None = resta troppo poco tempo: conviene restare accesi.
    prossimo = inizio_periodo(t) + PERIODO_S
    spento = prossimo - ANTICIPO_RISVEGLIO_S - ATTESA_SPEGNIMENTO_S - t
    if spento < SPENTO_MIN_S:
        return None
    return int(min(spento, SPENTO_MAX_S))


def motivo_per_restare_acceso(strato, orologio, ultimo_campione):
    # None = si può spegnere; altrimenti il motivo (scritto nel log) per cui si resta accesi.
    if not TEMPORIZZAZIONE_ATTIVA:
        return "temporizzazione disattivata (TEMPORIZZAZIONE_ATTIVA = False)"
    if not strato.disponibile():
        return f"modulo Strato non disponibile ({STRATO_SYSFS} assente)"
    if orologio is None:
        return "ora non sincronizzata"
    if os.path.exists(FILE_MANUTENZIONE):
        return "file MANUTENZIONE presente"
    ora = datetime.fromtimestamp(ultimo_campione if ultimo_campione is not None else time.time()).hour
    if ora in ORE_SEMPRE_ACCESO:
        return f"finestra giornaliera di accensione (ore {ora})"
    return None


def carica_stato_temporizzazione():
    try:
        with open(STATO_TEMPORIZZAZIONE_FILE) as f:
            return json.load(f)
    except Exception:
        return {}


def salva_stato_temporizzazione(stato):
    # Scrittura "atomica" (file temporaneo + rename): un taglio di corrente non lo lascia a metà.
    try:
        tmp = STATO_TEMPORIZZAZIONE_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(stato, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, STATO_TEMPORIZZAZIONE_FILE)
    except Exception as e:
        logging.error(f"Stato temporizzazione non salvato: {e}")


def spegni_sistema():
    # Spegnimento pulito di Linux. Se il servizio non gira come root serve una regola
    # sudoers per systemctl (vedi LEGGIMI).
    for cmd in (["systemctl", "--no-block", "poweroff"], ["sudo", "-n", "systemctl", "--no-block", "poweroff"]):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            if r.returncode == 0:
                return True
            logging.warning(f"'{' '.join(cmd)}' fallito ({r.returncode}): {(r.stdout + r.stderr).strip()}")
        except Exception as e:
            logging.warning(f"'{' '.join(cmd)}' fallito: {e}")
    return False


def spegni_fino_alla_prossima_ora(strato, spento_s, stato):
    # Programma la Strato e spegne. Ritorna False (e si resta accesi) se la Strato non
    # accetta i parametri o non avvia il ciclo. Una volta avviato il ciclo ritorna True
    # anche se il poweroff fallisce: la Strato toglierà comunque la corrente.
    try:
        strato.programma(ATTESA_SPEGNIMENTO_S, spento_s)
    except Exception as e:
        logging.error(f"Strato: parametri non accettati ({e}): resto acceso")
        return False
    t_avvio = time.time()
    stato["spegnimento_richiesto"] = t_avvio
    stato["spento_s"] = spento_s
    stato["risveglio_previsto"] = t_avvio + ATTESA_SPEGNIMENTO_S + spento_s
    salva_stato_temporizzazione(stato)
    logging.info(f"Spegnimento: taglio corrente alle {hms(t_avvio + ATTESA_SPEGNIMENTO_S)}, spento {spento_s} s, "
                 f"riaccensione prevista alle {hms(stato['risveglio_previsto'])}")
    for h in logging.getLogger().handlers:
        h.flush()
    os.sync()
    try:
        strato.avvia_ciclo()
    except Exception as e:
        logging.error(f"Strato: avvio del ciclo non riuscito ({e}): resto acceso")
        stato.pop("risveglio_previsto", None)
        salva_stato_temporizzazione(stato)
        return False
    if not spegni_sistema():
        logging.error("Poweroff non riuscito: la Strato taglierà la corrente a sistema acceso")
    return True


def registra_avvio(stato, orologio, up_avvio, up_ora):
    # Scrive nel log quanto è durato l'avvio e di quanto il risveglio reale si è scostato da
    # quello programmato: sono i numeri con cui si regola ANTICIPO_RISVEGLIO_S.
    previsto = stato.pop("risveglio_previsto", None)
    up = uptime_s()
    if up is None:
        return
    avvio_kernel = time.time() - up
    testo = (f"Avvio: kernel partito alle {hms(avvio_kernel)}, main avviato dopo {up_avvio:.0f} s, "
             f"ora {orologio or 'NON sincronizzata'} dopo {up_ora:.0f} s")
    if previsto is not None and abs(avvio_kernel - previsto) < 900:
        testo += f" | risveglio programmato per le {hms(previsto)} (scarto {avvio_kernel - previsto:+.0f} s)"
    else:
        testo += " | avvio non programmato dalla temporizzazione (accensione, riavvio o ritorno della corrente)"
    logging.info(testo)


def dati_modalita_prova():
    # MODALITA_PROVA: stessa struttura del record originale, senza leggere gli strumenti.
    probe = {"temperature": -1.0, "electrical_conductivity": -1.0, "dissolved_oxygen": -1.0,
             "salinity": -1.0, "turbidity_units": -1.0, "chlorophyll": -1.0}
    correntometro = {"velocity_east(m/s)": 0.000, "velocity_north(m/s)": 0.000, "velocity_up(m/s)": 0.000,
                     "speed(m/s)": 0.000, "direction(deg)": 0.000, "heading(deg)": 0.000,
                     "pitch(deg)": 0.000, "roll(deg)": 0.000}
    return probe, "MODALITA_PROVA: strumenti non letti", correntometro


def esegui_ciclo_misura(client, json_buffer):
    # Corpo del ciclo dell'originale (sezioni A-D), invariato salvo i rami MODALITA_PROVA.

    # --- A) Lettura di sonda e sensore di torbidità ---
    if MODALITA_PROVA:
        probe_data, probe_error, correntometro_prova = dati_modalita_prova()
    else:
        probe_data, probe_error = get_probe_data(client)
        client.close()    # chiude la porta Modbus: si libera la linea mentre si legge il correntometro e si aspetta

    # --- B) Costruzione del record. Questa è la struttura JSON che riceve il server. ---
    data_to_send = {
        "buoy_id": BUOY_ID,                                          # quale stazione ha misurato
        "timestamp": datetime.now().strftime('%Y-%m-%d %H:%M:%S'),   # ora della Raspberry (locale)
        "lat": 0.0, "lng": 0.0,                                      # posizione non gestita: sempre 0
        "error": probe_error,                                        # "" se tutto ok, altrimenti il motivo
        "PROBE": probe_data,                                         # sonda + sensore di torbidità
        "CORRENTOMETRO": correntometro_prova if MODALITA_PROVA else read_correntometro_data()   # la misura del correntometro avviene qui (può durare fino a ~2 min)
    }

    # --- C) Salvataggio locale: una riga JSON per record, in aggiunta ("a") ---
    with open(LOG_FILE, "a") as lf: lf.write(json.dumps(data_to_send) + "\n")
    json_buffer.append(data_to_send)

    # --- D) Invio al server ---
    if MODALITA_PROVA:
        logging.info("MODALITA_PROVA: record salvato in logs.json, invio al server saltato")
        json_buffer.clear()
        return
    if len(json_buffer) >= MAX_BUFFER_SIZE:      # con MAX_BUFFER_SIZE = 1 è sempre vero
        # Si invia in un'unica POST: eventuali record arretrati (coda) + quello appena misurato.
        all_logs = load_unsent_logs() + json_buffer
        try:
            resp = requests.post(ENDPOINT_API, json=all_logs, timeout=25)   # attesa massima 25 s
            if 200 <= resp.status_code < 300:       # codici 2xx = il server ha accettato
                logging.info(f"Invio OK ({len(all_logs)} record)")
                json_buffer.clear()
            else:
                # Il server ha risposto con un errore: i record vanno in coda e si riprova al ciclo dopo.
                save_unsent_logs(all_logs); json_buffer.clear()
        except Exception as e:
            # Nessuna connessione, timeout, ecc.: stessa cosa, si salva in coda.
            logging.error(f"Errore invio: {e}")
            save_unsent_logs(all_logs); json_buffer.clear()


def main():
    up_avvio = uptime_s() or 0.0          # secondi tra l'avvio del kernel e la partenza del main
    time.sleep(2); initialize_files()     # breve pausa all'avvio, poi crea la coda se manca
    json_buffer = []                      # record pronti ma non ancora inviati
    # Il client Modbus viene creato una volta sola; la porta si apre/chiude durante il ciclo.
    # timeout=2: attesa massima di 2 s per ogni risposta. 9600 baud, 8 bit, nessuna parità, 1 stop.
    client = ModbusSerialClient(port=PORT_MODBUS, baudrate=BAUD_MODBUS, timeout=2, parity='N', stopbits=1, bytesize=8)
    logging.info(f"--- Avvio Stazione {BUOY_ID} | Sonda: {ACTIVE_PROBE_MODEL} | temporizzazione "
                 f"{'ATTIVA' if TEMPORIZZAZIONE_ATTIVA else 'disattivata'}{' | MODALITA_PROVA' if MODALITA_PROVA else ''} ---")

    strato = StratoPi()
    stato = carica_stato_temporizzazione()

    # 1) Prima di tutto l'ora giusta: da lei dipendono quando misurare e quanto spegnere.
    orologio = attendi_ora_affidabile(ATTESA_SYNC_MAX_S)
    registra_avvio(stato, orologio, up_avvio, uptime_s() or 0.0)
    salva_stato_temporizzazione(stato)
    if TEMPORIZZAZIONE_ATTIVA:
        logging.info(f"Strato: {('parametri ' + str(strato.parametri())) if strato.disponibile() else 'modulo NON disponibile'}")

    try:
        while True:           # ciclo infinito: una misura per ora
            # 2) Misura, se c'è un'ora da misurare (aspettando che scocchi, se manca poco)
            periodo = periodo_da_misurare(time.time(), stato.get("ultimo_campione"))
            if periodo is not None:
                dormi_fino_a(periodo)
                esegui_ciclo_misura(client, json_buffer)
                stato["ultimo_campione"] = periodo
                salva_stato_temporizzazione(stato)

            # 3) Spegnimento fino all'ora successiva, se si può fare in sicurezza
            if orologio is None and ntp_sincronizzato():
                orologio = "NTP"
                logging.info("Ora sincronizzata via NTP")
            motivo = motivo_per_restare_acceso(strato, orologio, stato.get("ultimo_campione"))
            if motivo is None:
                spento = calcola_spento(time.time())
                if spento is None:
                    motivo = "troppo vicino alla prossima ora per spegnere"
                elif spegni_fino_alla_prossima_ora(strato, spento, stato):
                    while True:           # il sistema si sta spegnendo: non si fa più nulla
                        time.sleep(60)
                else:
                    motivo = "errore della Strato (vedi messaggio precedente)"

            # 4) Si resta accesi: come l'originale, si aspetta lo scoccare dell'ora successiva
            logging.info(f"Resto acceso fino alla prossima ora: {motivo}")
            dormi_fino_a(inizio_periodo(time.time()) + PERIODO_S)

    except KeyboardInterrupt: pass     # Ctrl+C: uscita pulita (utile solo se lanciato a mano)
    finally: client.close()            # in ogni caso si rilascia la porta seriale

# Parte solo se il file viene eseguito direttamente (non se viene importato da un altro script).
if __name__ == "__main__":
    main()
