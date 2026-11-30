import time
import json
import os
import logging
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

def main():
    time.sleep(2); initialize_files()
    json_buffer = []
    # Parametri seriali allineati allo script di test funzionante
    client = ModbusSerialClient(port=PORT_MODBUS, baudrate=BAUD_MODBUS, timeout=1, parity='N', stopbits=1, bytesize=8)
    logging.info(f"--- Avvio Stazione {BUOY_ID} | Sonda: {ACTIVE_PROBE_MODEL} ---")

    try:
        run_now = True
        while True:
            if not run_now: wait_until_next_hour()
            run_now = False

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
            
    except KeyboardInterrupt: pass
    finally: client.close()

if __name__ == "__main__":
    main()