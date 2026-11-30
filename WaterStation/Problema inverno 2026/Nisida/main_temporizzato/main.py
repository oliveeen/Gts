# =============================================================================
# main.py  -  STAZIONE NISIDA (BUOY_ID 2)  -  VERSIONE TEMPORIZZATA
#             (spegnimento della Raspberry tramite Strato Pi Base)
# =============================================================================
# Derivato dal main che gira a Nisida (copia in "Problema inverno 2026\Nisida\main.py",
# che resta invariata). Tutte le funzioni e le impostazioni dell'originale sono copiate
# SENZA MODIFICHE: lettura di sonda (ID 6) e sensore di torbidità (ID 8), record JSON,
# salvataggio e invio sono gli stessi. Cambia solo la gestione del tempo (sezione
# "TEMPORIZZAZIONE STRATO" e main()):
#   - la Strato riaccende la Raspberry alle xx:55 (ANTICIPO_RISVEGLIO_S = 5 minuti prima
#     dell'ora piena); il programma aspetta l'ora sincronizzata (NTP) e misura subito
#     (il record ha l'orario della misura, ~xx:56);
#   - alle (xx+1):00 pubblica il dato sul server;
#   - solo dopo aver fatto tutto, log compresi, si spegne in modo pulito e la Strato le
#     toglie corrente fino alle (xx+1):55; non si spegne se esiste il file MANUTENZIONE;
#   - tra la riaccensione e la pubblicazione ci sono ~5 minuti per collegarsi da remoto
#     (Raspberry Pi Connect) e creare il file MANUTENZIONE;
#   - nessuna doppia pubblicazione: l'ora viene segnata come pubblicata in
#     stato_temporizzazione.json (scrittura atomica) subito PRIMA dell'invio; se quel file
#     manca o è rovinato, l'ultima ora si ricava dall'ultimo record valido di logs.json
#     (se l'ultima riga è rovinata si leggono quelle precedenti);
#   - un'accensione non programmata (ritorno della corrente, riavvio) misura e pubblica
#     subito se l'ora corrente non è ancora coperta, come l'originale all'avvio;
#   - dopo un'accensione non programmata (es. corrente tolta e ridata a mano sul posto)
#     resta accesa almeno 10 minuti dall'accensione per collegarsi e creare il file
#     MANUTENZIONE; allo scadere ricontrolla il file e, se non c'è, si spegne fino alle :55;
#   - modem, sonda e sensore restano alimentati come prima: la Strato comanda solo la
#     Raspberry;
#   - se qualcosa impedisce di spegnere in sicurezza (modulo Strato assente, ora non
#     affidabile, permesso di spegnimento mancante, errore della Strato, file
#     MANUTENZIONE, finestra ORE_SEMPRE_ACCESO) resta acceso e misura ogni ora come
#     l'originale: il campionamento orario non dipende dalla temporizzazione.
#
# LOG E SPEGNIMENTO: l'originale scrive solo durante il ciclo di misura (system.log,
# logs.json, unsent_logs.json); tra una misura e l'altra dorme e basta. Con la Raspberry
# spenta quindi non si perde nessuna scrittura. Prima di spegnere i log vengono scaricati
# su disco (flush + sync) e un eventuale record rimasto in memoria (solo se
# MAX_BUFFER_SIZE > 1) viene messo in unsent_logs.json, da cui riparte all'invio successivo.
#
# File in più rispetto all'originale: stato_temporizzazione.json (ultima ora pubblicata e
# ultimo spegnimento programmato) e, solo se lo si crea a mano, MANUTENZIONE.
# Requisiti, prova in ufficio e installazione: LEGGIMI_codici.txt nella cartella
# "Problema inverno 2026".
# =============================================================================

import time
import json
import os
import logging
import math        # (temporizzazione) inizio dell'ora sull'epoch
import subprocess  # (temporizzazione) timedatectl, systemctl poweroff, sudo
import requests
import serial
from datetime import datetime, timedelta
from pymodbus.client import ModbusSerialClient
from pymodbus.constants import Endian 
# Import necessario per la decodifica del sensore ID 8
from pymodbus.payload import BinaryPayloadDecoder

# --- CONFIGURAZIONE PERCORSI ---
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# --- CONFIGURAZIONE HARDWARE ---
PORT_MODBUS = "/dev/serial0"
BAUD_MODBUS = 9600
SONDA_ID = 6 
NEW_SENSOR_ID = 8 # ID del sensore di torbidità standalone
BUOY_ID = 2 

# --- CONFIGURAZIONE LOGICA DATI ---
# False: ID 8 -> 'turbidity_units' | ID 6 -> 'chlorophyll'
# True:  ID 6 -> 'turbidity_units' | ID 8 -> 'chlorophyll'
SWAP_TURBIDITY_DATA = False 

# --- CONFIGURAZIONE SONDA ATTIVA ---
ACTIVE_PROBE_MODEL = "MODELLO_B"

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
CALIB_TEMP_MULT        = 1.013
CALIB_COND_MULT        = 3.7
CALIB_Ox_MULT          = 0.548
CALIB_SAL_MULT         = 0.948
CALIB_TORB_SONDA_MULT  = 0.176 
CALIB_TORB_SENSORE     = 1.0    

# --- CONFIGURAZIONE RETRY MODBUS ---
MAX_RETRIES = 10
RETRY_DELAY = 1  # secondi tra un tentativo e l'altro

# --- CONFIGURAZIONE INVIO & LOG ---
ENDPOINT_API = 'http://85.235.148.7:5000/addBuoyLog'
UNSENT_LOGS_FILE = os.path.join(BASE_DIR, "unsent_logs.json")
LOG_FILE = os.path.join(BASE_DIR, "logs.json")
MAX_BUFFER_SIZE = 1

# --- CONFIGURAZIONE TEMPORIZZAZIONE STRATO (risparmio energetico) ---
# Ogni ora: la Strato Pi Base ridà corrente alla Raspberry alle xx:55; appena pronta la
# Raspberry misura, alle (xx+1):00 pubblica il dato, scrive i log e si spegne fino alle
# (xx+1):55. Tra la riaccensione e la pubblicazione (~5 minuti) ci si può collegare con
# Raspberry Pi Connect e creare il file MANUTENZIONE per tenerla accesa.
# Con la Raspberry spenta la stazione consuma circa 3,5-4 W in meno (datasheet Strato: 320 mA a 12 V).
# MAX_BUFFER_SIZE (sopra) deve restare 1: a ogni spegnimento la memoria si svuota.
TEMPORIZZAZIONE_ATTIVA = True   # False = comportamento originale (sempre acceso)
STRATO_SYSFS = "/sys/class/stratopi"   # interfaccia del modulo kernel Sfera Labs "stratopi"
PERIODO_S = 3600                # una misura all'ora
ANTICIPO_RISVEGLIO_S = 300      # la corrente torna 5 minuti prima dell'ora piena (es. alle 14:55 per l'ora delle 15).
                                # Serve a due cose: ~5 minuti di stazione raggiungibile prima della pubblicazione (per
                                # creare il file MANUTENZIONE con calma) e misura pronta prima delle :00 anche nel
                                # caso peggiore: avvio ~1,0 min (prova di Salerno) + misura con sonda e sensore muti
                                # ~1,1 min (10 tentativi da ~3 s ciascuno) = ~2,1 min, quasi 3 minuti di margine.
                                # L'invio al server parte alle :00 e dura al massimo ~0,8 min (timeout 25 s + 25 s).
ATTESA_SPEGNIMENTO_S = 30       # secondi tra la richiesta di spegnimento e il taglio della corrente (la Raspberry si spegne in ~10-15 s)
SPENTO_MIN_S = 120              # se lo spegnimento durerebbe meno di così non conviene: si resta accesi fino alla misura
SPENTO_MAX_S = 3600             # limite di sicurezza: qualunque cosa succeda, la Raspberry si riaccende entro un'ora
FINESTRA_ATTESA_S = 600         # accensione non programmata (es. ritorno della corrente) senza la misura dell'ora corrente:
                                # si misura e pubblica subito, ma se la misura successiva è a meno di 10 minuti si
                                # aspetta quella (evita due record a pochi minuti di distanza)
ACCESO_DOPO_AVVIO_NON_PROGRAMMATO_S = 600   # accensione NON programmata dalla Strato (corrente tolta e ridata a mano
                                # sul posto, ritorno della corrente dopo un guasto, riavvio della Raspberry): resta
                                # accesa almeno 10 minuti dall'accensione, per collegarsi e creare il file MANUTENZIONE.
                                # Allo scadere si ricontrolla il file: se c'è resta accesa, altrimenti si spegne fino
                                # alle :55. Non ritarda mai una misura (se nel frattempo arrivano le :55 si misura e si
                                # pubblica alle :00 come sempre). Non vale per il riavvio del solo servizio. 0 = niente attesa.
TOLLERANZA_RISVEGLIO_S = 120    # un avvio conta come programmato se il kernel parte entro 2 minuti dalla riaccensione
                                # prevista dalla Strato (misurato a Nisida e Salerno: 0-10 s di scarto)
ATTESA_SYNC_MAX_S = 120         # all'avvio: secondi massimi di attesa della sincronizzazione NTP (il modem resta acceso)
ACCETTA_RTC = True              # se NTP non arriva ma c'è un RTC (/dev/rtc0, quello della Strato) l'ora si considera buona
ORE_SEMPRE_ACCESO = (12,)       # ore in cui la Raspberry resta accesa per collegarsi da remoto (Raspberry Pi Connect):
                                # con (12,) resta accesa dalla riaccensione delle 11:55 alla pubblicazione delle 13:00,
                                # poi si spegne. () = nessuna finestra. Il riavvio giornaliero del crontab di root è
                                # alle 03:30 (spostato il 30/11 dalle 12:59): con la temporizzazione a quell'ora la
                                # Raspberry è spenta e non scatta; scatta solo se resta sempre accesa (es. MANUTENZIONE)
FILE_MANUTENZIONE = os.path.join(BASE_DIR, "MANUTENZIONE")   # se esiste, la Raspberry non si spegne (touch MANUTENZIONE / rm MANUTENZIONE)
STATO_TEMPORIZZAZIONE_FILE = os.path.join(BASE_DIR, "stato_temporizzazione.json")
MODALITA_PROVA = False          # True solo per una prova: nessuno strumento letto, nessun invio al server,
                                # record segnaposto solo in logs.json. Tutto il resto (orologio, Strato, spegnimento) è reale.

logging.basicConfig(
    level=logging.INFO, 
    format='%(asctime)s - %(levelname)s - %(message)s',
    handlers=[logging.FileHandler(os.path.join(BASE_DIR, "system.log")), logging.StreamHandler()]
)

# --- FUNZIONI MODBUS ---

def _reset_serial_buffer(client):
    """Svuota il buffer di ingresso della seriale, se accessibile."""
    try:
        if getattr(client, "socket", None):
            client.socket.reset_input_buffer()
    except Exception:
        pass

def wake_up_probe(client):
    """'Sveglia' la sonda con una micro-read prima della lettura completa."""
    try:
        if not client.connected:
            client.connect()
            time.sleep(0.3)
        _reset_serial_buffer(client)
        client.read_holding_registers(address=0x0000, count=1, slave=SONDA_ID)
    except Exception as e:
        logging.debug(f"Wake-up sonda non riuscito (non bloccante): {e}")
    time.sleep(0.3)

def get_new_turbidity_sensor(client, retries=MAX_RETRIES, delay=RETRY_DELAY):
    """Legge il sensore ID 8 con retry. Restituisce -1.0 in caso di errore."""
    for attempt in range(1, retries + 1):
        try:
            if not client.connected: client.connect()
            response = client.read_holding_registers(address=0, count=2, slave=NEW_SENSOR_ID)
            
            if not response.isError():
                if attempt > 1:
                    logging.info(f"Sensore ID {NEW_SENSOR_ID}: lettura OK al tentativo {attempt}/{retries}")
                decoder = BinaryPayloadDecoder.fromRegisters(
                    response.registers, 
                    byteorder=Endian.Big, 
                    wordorder=Endian.Big
                )
                return float(decoder.decode_32bit_float())
            else:
                logging.warning(f"Sensore ID {NEW_SENSOR_ID} tentativo {attempt}/{retries} fallito: {response}")
        except Exception as e:
            logging.warning(f"Sensore ID {NEW_SENSOR_ID} tentativo {attempt}/{retries} eccezione: {e}")
        time.sleep(delay)
    
    logging.error(f"Errore Modbus ID {NEW_SENSOR_ID}: nessuna risposta dopo {retries} tentativi")
    return -1.0

def read_sonda_with_retry(client, conf, retries=MAX_RETRIES, delay=RETRY_DELAY):
    """Legge i registri della sonda multiparametrica (ID 6) con retry."""
    last_err = ""
    for attempt in range(1, retries + 1):
        try:
            if not client.connected:
                client.connect()
                time.sleep(0.3)
            _reset_serial_buffer(client)
            response = client.read_holding_registers(
                address=0x0000, count=conf["count"], slave=SONDA_ID
            )
            if not response.isError():
                if attempt > 1:
                    logging.info(f"Sonda ID {SONDA_ID}: lettura OK al tentativo {attempt}/{retries}")
                return response.registers, ""
            last_err = str(response)
            logging.warning(f"Sonda ID {SONDA_ID} tentativo {attempt}/{retries} fallito: {last_err}")
        except Exception as e:
            last_err = str(e)
            logging.warning(f"Sonda ID {SONDA_ID} tentativo {attempt}/{retries} eccezione: {last_err}")
        time.sleep(delay)
    err = f"Modbus ID {SONDA_ID}: nessuna risposta dopo {retries} tentativi ({last_err})"
    logging.error(err)
    return None, err

def get_probe_data(client):
    """Restituisce i dati della sonda gestendo i tentativi e gli errori indipendenti per ID 6 e ID 8."""
    default_probe = {
        "temperature": -1.0, "electrical_conductivity": -1.0, "dissolved_oxygen": -1.0,
        "salinity": -1.0, "turbidity_units": -1.0, "chlorophyll": -1.0
    }
    
    try:
        conf = PROBE_CONFIGS.get(ACTIVE_PROBE_MODEL)
        if conf is None:
            err = f"Modello sonda non configurato: {ACTIVE_PROBE_MODEL}"
            logging.error(err)
            return default_probe, err

        error_messages = []

        # 1. Sveglia della sonda ID 6
        wake_up_probe(client)

        # 2. Lettura Sonda Multiparametrica (ID 6) con retry
        regs, sonda_err = read_sonda_with_retry(client, conf)
        
        temp = -1.0
        cond = -1.0
        ox = -1.0
        sal = -1.0
        val_s6 = -1.0

        if regs is not None:
            m = conf["map"]
            try:
                temp = round((regs[m["temp"]] / 10) * CALIB_TEMP_MULT, 2)
                cond = round(regs[m["cond"]] * CALIB_COND_MULT, 2)
                ox   = round((regs[m["ox"]] / 100) * CALIB_Ox_MULT, 2)
                sal  = round((regs[m["sal"]] / 10) * CALIB_SAL_MULT, 2)
                
                raw_turb_sonda = (regs[m["turb"]] / 10) if m["turb"] is not None else 0.0
                val_s6 = round(raw_turb_sonda * CALIB_TORB_SONDA_MULT, 2)
            except Exception as e:
                err_dec = f"Errore decodifica registri sonda ID {SONDA_ID}: {e}"
                logging.error(err_dec)
                error_messages.append(err_dec)
        else:
            error_messages.append(sonda_err)

        # 3. Lettura Nuovo Sensore (ID 8) con retry
        time.sleep(0.2)
        val_id8_raw = get_new_turbidity_sensor(client)
        
        if val_id8_raw != -1.0:
            val_id8 = round(val_id8_raw * CALIB_TORB_SENSORE, 2)
        else:
            val_id8 = -1.0
            error_messages.append(f"Modbus Error ID {NEW_SENSOR_ID}: nessuna risposta")

        # 4. Gestione Swap
        if not SWAP_TURBIDITY_DATA:
            turb_final = val_id8
            cloro_final = val_s6
        else:
            turb_final = val_s6
            cloro_final = val_id8

        data = {
            "temperature":               temp,
            "electrical_conductivity": cond,
            "dissolved_oxygen":        ox,
            "salinity":                sal,
            "turbidity_units":         turb_final,
            "chlorophyll":             cloro_final
        }
        
        final_error_str = " | ".join(error_messages) if error_messages else ""
        return data, final_error_str

    except Exception as e:
        logging.error(f"System Error reading probe: {e}")
        return default_probe, str(e)

# --- GESTIONE INVIO E FILE ---

def initialize_files():
    if not os.path.exists(UNSENT_LOGS_FILE):
        with open(UNSENT_LOGS_FILE, "w") as f: json.dump([], f)

def save_unsent_logs(logs):
    try:
        existing = []
        if os.path.exists(UNSENT_LOGS_FILE):
            with open(UNSENT_LOGS_FILE, "r") as f:
                try: existing = json.load(f)
                except: existing = []
        existing.extend(logs)
        with open(UNSENT_LOGS_FILE, "w") as f: json.dump(existing[-1000:], f, indent=4)
    except Exception: pass

def load_unsent_logs():
    try:
        if os.path.exists(UNSENT_LOGS_FILE):
            with open(UNSENT_LOGS_FILE, "r") as f: logs = json.load(f)
            with open(UNSENT_LOGS_FILE, "w") as f: json.dump([], f)
            return logs
        return []
    except: return []

def wait_until_next_hour():
    now = datetime.now()
    next_hour = (now + timedelta(hours=1)).replace(minute=0, second=0, microsecond=0)
    time.sleep((next_hour - now).total_seconds())

# --- TEMPORIZZAZIONE STRATO ---
# Funzioni aggiunte per la versione temporizzata. Tutte le funzioni sopra (strumenti,
# file, invio) sono quelle dell'originale, non modificate. wait_until_next_hour() non
# viene più usata (la sostituisce dormi_fino_a()) ed è rimasta solo per non toccare l'originale.

class StratoPi:
    """
    Comandi alla Strato Pi Base attraverso il modulo kernel Sfera Labs "stratopi"
    (file in /sys/class/stratopi/power/):
      down_delay    secondi tra l'avvio del ciclo e il taglio della corrente (fabbrica 60)
      off_time      secondi senza corrente prima della riaccensione (fabbrica 5, massimo 99999)
      down_enabled  scrivendo 1 il ciclo parte (è la linea ShutdownEnable, GPIO16)
    I due tempi non sono permanenti: dopo la riaccensione la Strato torna ai valori di
    fabbrica (visto nella prova di Salerno), per questo si scrivono prima di ogni
    spegnimento. Non vanno mai salvati in memoria permanente (mcu/config), che sopporta
    solo 100.000 scritture.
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
    # è quella dell'ultimo spegnimento finché non arriva NTP (quasi un'ora indietro).
    # Con l'ora sbagliata si misurerebbe all'ora sbagliata e si programmerebbe male lo
    # spegnimento, quindi prima di tutto si aspetta la sincronizzazione.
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


#   OGNI MISURA "APPARTIENE" A UN'ORA PIENA: quella delle 15:00 si misura appena la Raspberry
#   è pronta dopo la riaccensione delle 14:55 (~14:56) e si pubblica alle 15:00.
#   stato_temporizzazione.json ricorda l'ultima ora pubblicata ("ultimo_campione"): è così che
#   il programma sa se l'ora è già coperta. Viene scritto subito PRIMA dell'invio, così
#   un'interruzione durante l'invio non porta mai a pubblicare due volte la stessa ora.

def periodo_da_misurare(t, ultimo_campione):
    # Quale ora misurare adesso. Ritorna l'inizio di quell'ora (epoch) oppure None.
    #  - siamo nei 5 minuti prima dell'ora successiva (es. risveglio programmato, 14:56)
    #    -> l'ora successiva (15:00), se non è già stata pubblicata;
    #  - l'ora corrente non è stata pubblicata (es. ritorno della corrente alle 14:20)
    #    -> l'ora corrente, subito, come l'originale all'avvio; ma se la misura successiva
    #    è entro FINESTRA_ATTESA_S si aspetta quella;
    #  - altrimenti None (es. riavvio del servizio dopo la pubblicazione).
    corrente = inizio_periodo(t)
    prossimo = corrente + PERIODO_S
    if prossimo - t <= ANTICIPO_RISVEGLIO_S:
        return None if ultimo_campione == prossimo else prossimo
    if ultimo_campione == corrente:
        return None
    if prossimo - t <= ANTICIPO_RISVEGLIO_S + FINESTRA_ATTESA_S:
        return None
    return corrente


def prossimo_periodo(t, ultimo_campione):
    # L'ora piena della prossima misura: la successiva, oppure quella dopo se la successiva
    # risulta già pubblicata (per sicurezza, es. se NTP riporta l'orologio indietro di
    # qualche secondo subito dopo la pubblicazione delle :00).
    prossimo = inizio_periodo(t) + PERIODO_S
    if ultimo_campione == prossimo:
        prossimo += PERIODO_S
    return prossimo


def calcola_spento(t, ultimo_campione):
    # Secondi di spegnimento perché la corrente torni ANTICIPO_RISVEGLIO_S prima della
    # prossima misura, tenendo conto dei ATTESA_SPEGNIMENTO_S che passano prima del taglio.
    # None = resta troppo poco tempo: conviene restare accesi.
    risveglio = prossimo_periodo(t, ultimo_campione) - ANTICIPO_RISVEGLIO_S
    spento = risveglio - ATTESA_SPEGNIMENTO_S - t
    if spento < SPENTO_MIN_S:
        return None
    return int(min(spento, SPENTO_MAX_S))


def permesso_di_spegnere():
    # Lo spegnimento pulito di Linux richiede root, oppure (servizio con "User=") una regola
    # sudoers senza password per "systemctl --no-block poweroff" (vedi LEGGIMI).
    # Si controlla PRIMA di avviare il ciclo della Strato: senza permesso la Strato
    # toglierebbe la corrente a sistema acceso.
    # Ritorna "root", "sudo" oppure None (permesso mancante: si resta accesi).
    if os.geteuid() == 0:
        return "root"
    try:
        r = subprocess.run(["sudo", "-n", "-l", "systemctl", "--no-block", "poweroff"],
                           capture_output=True, text=True, timeout=10)
        if r.returncode == 0:
            return "sudo"
    except Exception:
        pass
    return None


def motivo_per_restare_acceso(strato, orologio, ultimo_campione, permesso):
    # None = si può spegnere; altrimenti il motivo (scritto nel log) per cui si resta accesi.
    if not TEMPORIZZAZIONE_ATTIVA:
        return "temporizzazione disattivata (TEMPORIZZAZIONE_ATTIVA = False)"
    if not strato.disponibile():
        return f"modulo Strato non disponibile ({STRATO_SYSFS} assente)"
    if permesso is None:
        return "manca il permesso di spegnere il sistema (servizio non root senza regola sudoers, vedi LEGGIMI)"
    if orologio is None:
        return "ora non sincronizzata"
    if os.path.exists(FILE_MANUTENZIONE):
        return "file MANUTENZIONE presente"
    ora = datetime.fromtimestamp(ultimo_campione if ultimo_campione is not None else time.time()).hour
    if ora in ORE_SEMPRE_ACCESO:
        return f"finestra giornaliera di accensione (ore {ora})"
    return None


def ultimo_campione_da_logs_json():
    # Ripiego se stato_temporizzazione.json manca o è illeggibile: l'ora a cui appartiene
    # l'ultimo record VALIDO di logs.json. Si legge dal fondo del file; se l'ultima riga è
    # rovinata (es. scrittura interrotta da un taglio di corrente) si risale alle precedenti.
    # Nel dubbio l'ora conta come già pubblicata: meglio un dato in meno che uno doppio.
    try:
        with open(LOG_FILE, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 65536))      # bastano le ultime righe
            righe = f.read().decode("utf-8", errors="replace").splitlines()
    except Exception:
        return None
    for riga in reversed(righe):
        try:
            t = datetime.strptime(json.loads(riga)["timestamp"], '%Y-%m-%d %H:%M:%S').timestamp()
        except Exception:
            continue                              # riga rovinata o incompleta: si passa alla precedente
        # misura fatta nei 5 minuti prima dell'ora piena -> appartiene a quell'ora
        return inizio_periodo(t + ANTICIPO_RISVEGLIO_S)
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
    # Spegnimento pulito di Linux (vedi permesso_di_spegnere).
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
    # Tutti i log su disco prima di spegnere: flush dei file di log e sync del filesystem.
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
    # Ritorna True se è il risveglio programmato dalla Strato, False se è un'accensione non
    # programmata (corrente ridata a mano, ritorno della corrente, riavvio), None se non si
    # può sapere (/proc/uptime illeggibile).
    previsto = stato.pop("risveglio_previsto", None)
    up = uptime_s()
    if up is None:
        return None
    avvio_kernel = time.time() - up
    testo = (f"Avvio: kernel partito alle {hms(avvio_kernel)}, main avviato dopo {up_avvio:.0f} s, "
             f"ora {orologio or 'NON sincronizzata'} dopo {up_ora:.0f} s")
    programmato = previsto is not None and abs(avvio_kernel - previsto) <= TOLLERANZA_RISVEGLIO_S
    if programmato:
        testo += f" | risveglio programmato per le {hms(previsto)} (scarto {avvio_kernel - previsto:+.0f} s)"
    else:
        testo += " | avvio non programmato dalla temporizzazione (accensione, riavvio o ritorno della corrente)"
        if previsto is not None:
            testo += f"; la Strato l'avrebbe riaccesa alle {hms(previsto)}"
    logging.info(testo)
    return programmato


def accesso_rimanente_s(programmato):
    # Dopo un'accensione non programmata: secondi che mancano ai
    # ACCESO_DOPO_AVVIO_NON_PROGRAMMATO_S dall'accensione. Si contano sull'uptime, che non
    # risente delle correzioni dell'orologio. 0 = nessuna attesa (risveglio programmato,
    # riavvio del solo servizio a sistema acceso da tempo, tempo già passato).
    if programmato is not False:
        return 0.0
    up = uptime_s()
    if up is None:
        return 0.0
    return max(0.0, ACCESO_DOPO_AVVIO_NON_PROGRAMMATO_S - up)


def dati_modalita_prova():
    # MODALITA_PROVA: stessa struttura del record originale, senza leggere gli strumenti.
    probe = {"temperature": -1.0, "electrical_conductivity": -1.0, "dissolved_oxygen": -1.0,
             "salinity": -1.0, "turbidity_units": -1.0, "chlorophyll": -1.0}
    return probe, "MODALITA_PROVA: strumenti non letti"


def misura_e_registra(client, json_buffer):
    # Prima parte del ciclo del main originale (lettura strumenti, record, logs.json),
    # invariata salvo il ramo MODALITA_PROVA.
    if MODALITA_PROVA:
        probe_data, probe_error = dati_modalita_prova()
    else:
        probe_data, probe_error = get_probe_data(client)

    data_to_send = {
        "buoy_id": BUOY_ID,
        "timestamp": datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        "lat": 0.0, "lng": 0.0,
        "error": probe_error,
        "PROBE": probe_data
    }

    with open(LOG_FILE, "a") as lf: lf.write(json.dumps(data_to_send) + "\n")
    json_buffer.append(data_to_send)


def pubblica(client, json_buffer):
    # Seconda parte del ciclo del main originale (invio al server, coda unsent_logs.json),
    # invariata salvo il ramo MODALITA_PROVA.
    if MODALITA_PROVA:
        logging.info("MODALITA_PROVA: record salvato in logs.json, invio al server saltato")
        json_buffer.clear()
        client.close()
        return
    if len(json_buffer) >= MAX_BUFFER_SIZE:
        all_logs = load_unsent_logs() + json_buffer
        try:
            resp = requests.post(ENDPOINT_API, json=all_logs, timeout=25)
            if 200 <= resp.status_code < 300:
                logging.info(f"Invio OK ({len(all_logs)} record)")
                json_buffer.clear()
            else:
                logging.warning(f"Errore Server {resp.status_code}. Salvataggio locale.")
                save_unsent_logs(all_logs); json_buffer.clear()
        except Exception as e:
            logging.error(f"Errore invio: {e}")
            save_unsent_logs(all_logs); json_buffer.clear()

    # Chiusura client per liberare la seriale durante l'attesa
    client.close()


def main():
    up_avvio = uptime_s() or 0.0          # secondi tra l'avvio del kernel e la partenza del main
    time.sleep(2); initialize_files()
    json_buffer = []
    # Parametri seriali allineati allo script di test funzionante
    client = ModbusSerialClient(port=PORT_MODBUS, baudrate=BAUD_MODBUS, timeout=1, parity='N', stopbits=1, bytesize=8)
    logging.info(f"--- Avvio Stazione {BUOY_ID} | Sonda: {ACTIVE_PROBE_MODEL} | temporizzazione "
                 f"{'ATTIVA' if TEMPORIZZAZIONE_ATTIVA else 'disattivata'}{' | MODALITA_PROVA' if MODALITA_PROVA else ''} ---")

    strato = StratoPi()
    stato = carica_stato_temporizzazione()
    if stato.get("ultimo_campione") is None:
        # Stato mancante o rovinato (o prima installazione): ultima ora ricavata da logs.json
        da_log = ultimo_campione_da_logs_json()
        if da_log is not None:
            stato["ultimo_campione"] = da_log
            logging.warning(f"stato_temporizzazione.json mancante o illeggibile: ultima ora pubblicata "
                            f"ricavata da logs.json ({datetime.fromtimestamp(da_log).strftime('%d/%m %H:%M')})")

    # 1) Prima di tutto l'ora giusta: da lei dipendono quando misurare e quanto spegnere.
    orologio = attendi_ora_affidabile(ATTESA_SYNC_MAX_S)
    programmato = registra_avvio(stato, orologio, up_avvio, uptime_s() or 0.0)
    salva_stato_temporizzazione(stato)
    permesso = permesso_di_spegnere()
    if TEMPORIZZAZIONE_ATTIVA:
        logging.info(f"Strato: {('parametri ' + str(strato.parametri())) if strato.disponibile() else 'modulo NON disponibile'}"
                     f" | permesso di spegnere: {permesso or 'MANCANTE'}")
        if MAX_BUFFER_SIZE != 1:
            logging.warning(f"MAX_BUFFER_SIZE = {MAX_BUFFER_SIZE} non funziona con la temporizzazione: la memoria si "
                            f"svuota a ogni spegnimento e i record resterebbero in unsent_logs.json senza essere "
                            f"inviati. Rimettere MAX_BUFFER_SIZE = 1.")

    try:
        while True:           # ciclo infinito: una misura per ora
            # 2) Misura subito, se c'è un'ora da misurare; pubblicazione all'ora piena
            periodo = periodo_da_misurare(time.time(), stato.get("ultimo_campione"))
            if periodo is not None:
                logging.info(f"Misura per l'ora delle {hms(periodo)[:5]}")
                misura_e_registra(client, json_buffer)
                if time.time() < periodo:
                    # Fino alle :00 la stazione resta accesa e raggiungibile: si può creare il
                    # file MANUTENZIONE, che viene controllato solo dopo la pubblicazione.
                    logging.info(f"Pubblicazione alle {hms(periodo)} (fino ad allora si può creare il file MANUTENZIONE)")
                    dormi_fino_a(periodo)
                # Da qui l'ora conta come pubblicata: lo stato si salva PRIMA dell'invio, così
                # un'interruzione durante l'invio non porta mai a ripubblicare la stessa ora.
                # (Un'interruzione prima di questo punto fa solo ripetere la misura, che non
                # era ancora stata inviata.)
                stato["ultimo_campione"] = periodo
                salva_stato_temporizzazione(stato)
                pubblica(client, json_buffer)

            # 3) Spegnimento fino alla riaccensione successiva (xx:55), solo dopo aver fatto
            #    tutto (misura, pubblicazione, log) e se si può fare in sicurezza
            if orologio is None and ntp_sincronizzato():
                orologio = "NTP"
                logging.info("Ora sincronizzata via NTP")
            ultimo = stato.get("ultimo_campione")
            motivo = motivo_per_restare_acceso(strato, orologio, ultimo, permesso)
            accesso = accesso_rimanente_s(programmato)
            if motivo is None and accesso >= 1:
                # Accensione non programmata (es. corrente tolta e ridata a mano): si resta accesi
                # fino a ACCESO_DOPO_AVVIO_NON_PROGRAMMATO_S dall'accensione, per collegarsi e
                # creare il file MANUTENZIONE. Allo scadere si ripassa di qui e si ricontrolla
                # tutto, file compreso. Se prima arriva la riaccensione delle :55 si misura e si
                # pubblica come sempre (l'attesa non ritarda mai una misura).
                fine = time.time() + accesso
                if fine < prossimo_periodo(time.time(), ultimo) - ANTICIPO_RISVEGLIO_S:
                    logging.info(f"Avvio non programmato: resto acceso fino alle {hms(fine)} per l'accesso da "
                                 f"remoto, poi si ricontrolla il file MANUTENZIONE")
                    dormi_fino_a(fine)
                    continue
                motivo = "avvio non programmato (tempo per l'accesso da remoto)"
            if motivo is None:
                spento = calcola_spento(time.time(), ultimo)
                if spento is None:
                    motivo = "troppo vicino alla prossima misura per spegnere"
                else:
                    if json_buffer:
                        # Solo con MAX_BUFFER_SIZE > 1: quello che è in memoria si perderebbe allo spegnimento.
                        save_unsent_logs(json_buffer); json_buffer.clear()
                        logging.info("Record non ancora inviati salvati in unsent_logs.json prima dello spegnimento")
                    if spegni_fino_alla_prossima_ora(strato, spento, stato):
                        while True:           # il sistema si sta spegnendo: non si fa più nulla
                            time.sleep(60)
                    motivo = "errore della Strato (vedi messaggio precedente)"

            # 4) Si resta accesi: si aspetta l'ora della riaccensione successiva (es. 15:55 per
            #    le 16:00) e si prosegue come se la Strato avesse riacceso la Raspberry
            prossima = prossimo_periodo(time.time(), ultimo) - ANTICIPO_RISVEGLIO_S
            logging.info(f"Resto acceso fino alla prossima misura (alle {hms(prossima)}): {motivo}")
            dormi_fino_a(prossima)

    except KeyboardInterrupt: pass
    finally: client.close()

if __name__ == "__main__":
    main()
