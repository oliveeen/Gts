#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# test_temporizzazione_strato.py  -  PROVA DELLO SPEGNIMENTO TEMPORIZZATO (Strato Pi Base)
# =============================================================================
# A COSA SERVE
#   Verifica su una stazione in ufficio (Salerno) che la Strato Pi Base sappia
#   spegnere la Raspberry per un tempo scelto da noi e poi riaccenderla da sola.
#   Misura anche i tempi che servono per regolare il main temporizzato:
#     - quanto dopo il previsto riparte davvero la Raspberry (avvio del kernel);
#     - quanto ci mette il sistema ad avviarsi fino a questo script;
#     - quanto ci mette l'orologio a sincronizzarsi (NTP via modem, oppure RTC);
#     - se la Strato conserva i parametri (attesa, tempo di spegnimento) dopo il ciclo.
#
# COME FUNZIONA LA STRATO (Strato Pi Base User Guide p.23 + "Logic Controller
# Advanced Configuration Guide" Sfera Labs, comandi XPW/XPO)
#   Quando si alza la linea "ShutdownEnable" (GPIO16) la Strato aspetta
#   "down_delay" secondi (fabbrica: 60), poi toglie corrente alla Raspberry per
#   "off_time" secondi (fabbrica: 5, massimo 99999), poi la riaccende.
#   Nel frattempo la Raspberry si spegne in modo pulito (systemctl poweroff).
#   I due tempi NON sono permanenti: valgono fino al prossimo spegnimento della
#   Strato stessa. Per questo si scrivono prima di ogni ciclo (e non si salvano
#   mai in memoria permanente, che sopporta solo 100.000 scritture).
#
# DUE MODI DI PARLARE CON LA STRATO (lo script sceglie da solo, --backend per forzare)
#   sysfs    modulo kernel Sfera Labs "stratopi" (/sys/class/stratopi/power/...).
#            Richiede firmware MCU >= 4.0. È il modo previsto per il main.
#   seriale  modulo "soft_uart" (/dev/ttySOFT0, GPIO13/19, 1200 baud) per i comandi
#            XPW/XPO, più GPIO16 alzato con "pinctrl". Piano B se il modulo kernel
#            non si può installare. Serve pyserial (c'è nel venv della stazione).
#
# COMANDI (tutti con sudo; "info" funziona anche senza, ma vede meno cose)
#   info          solo lettura: modulo Strato, firmware, parametri, orologio, servizi
#   ciclo         programma e avvia uno o più cicli spegnimento/riaccensione
#   annulla       ferma una prova in corso (da lanciare prima del prossimo spegnimento)
#   riepilogo     stampa la tabella dei cicli eseguiti
#   dopo-riavvio  lo lancia da solo, all'avvio, il servizio di prova: non usarlo a mano
#
# ESEMPI
#   sudo python3 test_temporizzazione_strato.py info
#   sudo python3 test_temporizzazione_strato.py ciclo --spento 120
#   sudo python3 test_temporizzazione_strato.py ciclo --allinea 10 --ripeti 6
#   sudo python3 test_temporizzazione_strato.py ciclo --spento 3000 --a-secco
#
# FILE CHE CREA (nella stessa cartella dello script)
#   test_strato.log           diario di tutto quello che fa
#   test_strato_cicli.csv     una riga per ogni riaccensione, con i tempi misurati
#   stato_test_strato.json    prova in corso (si cancella da solo alla fine)
#   /etc/systemd/system/test-strato-dopo-avvio.service   servizio temporaneo che
#                             rilancia lo script ad ogni avvio (si rimuove da solo)
# =============================================================================

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time
from datetime import datetime

CARTELLA = os.path.dirname(os.path.abspath(__file__))
FILE_STATO = os.path.join(CARTELLA, "stato_test_strato.json")
FILE_LOG = os.path.join(CARTELLA, "test_strato.log")
FILE_CSV = os.path.join(CARTELLA, "test_strato_cicli.csv")

NOME_UNITA = "test-strato-dopo-avvio.service"
PERCORSO_UNITA = os.environ.get("STRATO_PERCORSO_UNITA", "/etc/systemd/system/" + NOME_UNITA)

# Percorsi delle interfacce (modificabili con variabili d'ambiente solo per le prove a banco)
SYSFS = os.environ.get("STRATO_SYSFS", "/sys/class/stratopi")
SOFT_UART = os.environ.get("STRATO_SOFT_UART", "/dev/ttySOFT0")
GPIO_SHUTDOWN = 16                 # linea ShutdownEnable della Strato Pi Base

# Valori di fabbrica della Strato (usati per ripristinarli dopo una prova)
FABBRICA_ATTESA = 60
FABBRICA_SPENTO = 5

ATTESA_MINIMA = 15                 # la Raspberry deve fare in tempo a spegnersi prima del taglio
SPENTO_MINIMO_ALLINEATO = 30       # con --allinea, se resta meno di così si salta alla marca successiva
ATTESA_SYNC_MAX_S = 180            # dopo l'avvio, quanto aspettare la sincronizzazione dell'orologio

COLONNE_CSV = [
    "ciclo", "backend", "attesa_s", "spento_s", "abilitato_alle", "risveglio_previsto",
    "avvio_kernel", "ritardo_risveglio_s", "script_avviato_dopo_s", "ora_sincronizzata_dopo_s",
    "marca", "pronto_prima_della_marca_s", "orologio", "parametri_dopo_riavvio",
]


# ----------------------------------------------------------------------------- utilità

def log(msg):
    """Scrive a video e in coda a test_strato.log, con data e ora."""
    riga = f"{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}  {msg}"
    print(riga, flush=True)
    try:
        with open(FILE_LOG, "a", encoding="utf-8") as f:
            f.write(riga + "\n")
    except Exception:
        pass


def hms(t):
    """Epoch -> 'HH:MM:SS' (ora locale). None -> '-'."""
    return "-" if t is None else datetime.fromtimestamp(t).strftime("%H:%M:%S")


def esegui(cmd, timeout=10):
    """Lancia un comando e restituisce (codice, testo). Non solleva eccezioni."""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as e:
        return -1, f"{e.__class__.__name__}: {e}"


def leggi_testo(percorso):
    try:
        with open(percorso, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except Exception as e:
        return f"? ({e.__class__.__name__})"


def uptime_s():
    """Secondi trascorsi dall'avvio del kernel (non dipendono dall'orologio)."""
    with open("/proc/uptime") as f:
        return float(f.read().split()[0])


def ora_sincronizzata():
    """True se systemd-timesyncd dichiara l'orologio sincronizzato via NTP."""
    codice, testo = esegui(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], timeout=5)
    return codice == 0 and testo.strip() == "yes"


def rtc_presente():
    return os.path.exists("/dev/rtc0")


def richiedi_root():
    if os.geteuid() != 0:
        print("Questo comando va lanciato con sudo.")
        sys.exit(1)


def calcola_spento_allineato(t, periodo_s, anticipo_s, attesa_s, minimo=SPENTO_MINIMO_ALLINEATO):
    """Tempo di spegnimento perché la Raspberry riparta 'anticipo_s' prima della prossima
    marca (multiplo di periodo_s). Stessa formula che userà il main ogni ora.
    Le marche sono calcolate sull'epoch: con periodi che dividono l'ora cadono su
    :00, :10, ... anche in ora locale (l'Italia ha fusi a ore intere)."""
    marca = (math.floor(t / periodo_s) + 1) * periodo_s
    spento = marca - anticipo_s - attesa_s - t
    while spento < minimo:
        marca += periodo_s
        spento += periodo_s
    return int(round(spento)), marca


# ----------------------------------------------------------------------------- Strato

class StratoSysfs:
    """Strato tramite modulo kernel Sfera Labs (/sys/class/stratopi)."""
    chiave = "sysfs"
    descrizione = "modulo kernel stratopi (sysfs)"

    def __init__(self, base=None):
        self.base = base or SYSFS

    def disponibile(self):
        return os.path.isfile(os.path.join(self.base, "power", "off_time"))

    def leggi(self, rel):
        return leggi_testo(os.path.join(self.base, rel))

    def scrivi(self, rel, valore):
        with open(os.path.join(self.base, rel), "w") as f:
            f.write(str(valore))

    def firmware(self):
        return self.leggi("mcu/fw_version")

    def parametri(self):
        return {
            "down_enabled": self.leggi("power/down_enabled"),
            "down_delay": self.leggi("power/down_delay"),
            "off_time": self.leggi("power/off_time"),
            "down_enable_mode": self.leggi("power/down_enable_mode"),
        }

    def watchdog(self):
        return {n: self.leggi("watchdog/" + n) for n in ("enabled", "expired", "timeout", "down_delay", "enable_mode")}

    def imposta(self, attesa, spento):
        self.scrivi("power/down_delay", attesa)
        self.scrivi("power/off_time", spento)
        return int(self.leggi("power/down_delay")), int(self.leggi("power/off_time"))

    def avvia(self):
        self.scrivi("power/down_enabled", 1)

    def disattiva(self):
        self.scrivi("power/down_enabled", 0)


class StratoSeriale:
    """Strato tramite seriale software (soft_uart, 1200 8N1) + GPIO16 con pinctrl.
    Protocollo: comandi ASCII che iniziano con 'X', senza terminatore; la Strato
    risponde ripetendo il comando (impostazione) o con il valore (interrogazione '?')."""
    chiave = "seriale"
    descrizione = "seriale software " + SOFT_UART + " + GPIO16"

    def __init__(self, porta=None):
        self.porta = porta or SOFT_UART

    def disponibile(self):
        return os.path.exists(self.porta)

    def comando(self, cmd):
        import serial  # pyserial: presente nel venv della stazione
        with serial.Serial(self.porta, 1200, timeout=3) as s:
            s.reset_input_buffer()
            s.write(cmd.encode("ascii"))
            risposta = s.read(1)                 # primo carattere: fino a 3 s
            if risposta:
                s.timeout = 0.5                  # poi si legge finché c'è silenzio
                while True:
                    c = s.read(1)
                    if not c:
                        break
                    risposta += c
            return risposta.decode("ascii", errors="replace").strip()

    def _valore(self, cmd):
        r = self.comando(cmd)
        return r[3:] if r.startswith(cmd[:3]) else f"? (risposta '{r}')"

    def firmware(self):
        r = self.comando("XFW?")
        return r or "? (nessuna risposta)"

    def parametri(self):
        return {"down_delay": self._valore("XPW?"), "off_time": self._valore("XPO?"),
                "down_enable_mode": self._valore("XPE?")}

    def watchdog(self):
        return {"timeout": self._valore("XWH?"), "down_delay": self._valore("XWW?"),
                "enable_mode": self._valore("XWE?")}

    def imposta(self, attesa, spento):
        for cmd in (f"XPW{attesa:05d}", f"XPO{spento:05d}"):
            r = self.comando(cmd)
            if r != cmd:
                raise RuntimeError(f"la Strato ha risposto '{r}' al comando {cmd}")
        return int(self._valore("XPW?")), int(self._valore("XPO?"))

    def _gpio16(self, livello):
        for cmd in (["pinctrl", "set", str(GPIO_SHUTDOWN), "op", livello],
                    ["raspi-gpio", "set", str(GPIO_SHUTDOWN), "op", livello]):
            codice, testo = esegui(cmd)
            if codice == 0:
                return
        raise RuntimeError(f"impossibile impostare GPIO16 ({testo})")

    def avvia(self):
        self._gpio16("dh")

    def disattiva(self):
        self._gpio16("dl")


def scegli_backend(preferenza="auto"):
    candidati = {"sysfs": StratoSysfs, "seriale": StratoSeriale}
    if preferenza in candidati:
        b = candidati[preferenza]()
        return b if b.disponibile() else None
    for cls in (StratoSysfs, StratoSeriale):
        b = cls()
        if b.disponibile():
            return b
    return None


# ----------------------------------------------------------------------------- stato e servizio di avvio

def carica_stato():
    try:
        with open(FILE_STATO, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return None


def salva_stato(stato):
    tmp = FILE_STATO + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(stato, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, FILE_STATO)


def installa_unita():
    """Servizio temporaneo che rilancia questo script ad ogni avvio (Type=simple:
    non rallenta l'avvio degli altri servizi)."""
    contenuto = (
        "[Unit]\n"
        "Description=Prova temporizzazione Strato Pi (misure dopo il riavvio)\n"
        "After=local-fs.target\n\n"
        "[Service]\n"
        "Type=simple\n"
        f'ExecStart="{sys.executable}" "{os.path.abspath(__file__)}" dopo-riavvio\n\n'
        "[Install]\n"
        "WantedBy=multi-user.target\n"
    )
    with open(PERCORSO_UNITA, "w") as f:
        f.write(contenuto)
    esegui(["systemctl", "daemon-reload"])
    codice, testo = esegui(["systemctl", "enable", NOME_UNITA])
    if codice != 0:
        raise RuntimeError(f"systemctl enable non riuscito: {testo}")
    log(f"Servizio di prova {NOME_UNITA} installato e abilitato")


def rimuovi_unita():
    if os.path.exists(PERCORSO_UNITA):
        esegui(["systemctl", "disable", NOME_UNITA])
        try:
            os.remove(PERCORSO_UNITA)
        except Exception:
            pass
        esegui(["systemctl", "daemon-reload"])
        log(f"Servizio di prova {NOME_UNITA} rimosso")


def spegni_sistema():
    """Spegnimento pulito della Raspberry. La Strato toglierà corrente comunque."""
    for cmd in (["systemctl", "--no-block", "poweroff"], ["systemctl", "poweroff"]):
        codice, testo = esegui(cmd, timeout=30)
        if codice == 0:
            return True
        log(f"ATTENZIONE: '{' '.join(cmd)}' ha risposto {codice}: {testo}")
    log("ERRORE: spegnimento pulito non riuscito, la Strato taglierà la corrente a sistema acceso")
    return False


# ----------------------------------------------------------------------------- comandi

def cmd_info(a):
    print("=" * 78)
    print(f"Data/ora           {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}   (utente: {'root' if os.geteuid() == 0 else 'NON root: alcune voci mancano'})")
    print(f"Host               {os.uname().nodename}")
    print(f"Modello            {leggi_testo('/proc/device-tree/model').rstrip(chr(0))}")
    sistema = "?"
    for riga in leggi_testo("/etc/os-release").splitlines():
        if riga.startswith("PRETTY_NAME="):
            sistema = riga.split("=", 1)[1].strip('"')
    print(f"Sistema            {sistema}, kernel {os.uname().release}, Python {sys.version.split()[0]}")
    try:
        print(f"Acceso da          {uptime_s() / 60:.1f} min")
    except Exception:
        pass
    analisi = esegui(["systemd-analyze"])[1]
    print(f"Avvio (systemd)    {analisi.splitlines()[0] if analisi else '?'}")

    print("-" * 78 + "\nSTRATO")
    codice, mods = esegui(["lsmod"])
    caricati = [m for m in ("stratopi", "soft_uart") if any(r.split()[0] == m for r in mods.splitlines()[1:] if r.split())]
    print(f"Moduli caricati    {', '.join(caricati) or 'nessuno (né stratopi né soft_uart)'}")
    for cfg in ("/boot/firmware/config.txt", "/boot/config.txt"):
        if os.path.exists(cfg):
            righe = [r.strip() for r in leggi_testo(cfg).splitlines()
                     if any(k in r for k in ("stratopi", "i2c-rtc", "i2c_arm", "enable_uart", "disable-bt", "miniuart"))]
            print(f"{cfg:<18} {' | '.join(righe) or '(nessuna riga stratopi / rtc / uart)'}")
            break
    for b in (StratoSysfs(), StratoSeriale()):
        if not b.disponibile():
            print(f"{b.chiave:<18} non disponibile")
            continue
        try:
            print(f"{b.chiave:<18} DISPONIBILE ({b.descrizione})")
            print(f"  firmware MCU     {b.firmware()}")
            print(f"  spegnimento      {b.parametri()}")
            print(f"  watchdog         {b.watchdog()}")
        except Exception as e:
            print(f"  errore lettura   {e}")
    if scegli_backend() is None:
        print("=> NESSUNA via per programmare la Strato: installare il modulo kernel (vedi LEGGIMI).")

    print("-" * 78 + "\nOROLOGIO")
    print(f"NTP sincronizzato  {'sì' if ora_sincronizzata() else 'NO'}   ({esegui(['timedatectl', 'show', '-p', 'Timezone', '--value'])[1]})")
    testo_rtc = "presente" if rtc_presente() else \
        "ASSENTE: alla riaccensione l'ora viene da fake-hwclock finché non arriva NTP"
    print(f"RTC (/dev/rtc0)    {testo_rtc}")
    if rtc_presente() and os.geteuid() == 0:
        print(f"hwclock -r         {esegui(['hwclock', '-r'])[1]}")
    codice, testo = esegui(["dpkg-query", "-W", "-f=${Status}", "fake-hwclock"])
    print(f"fake-hwclock       {'installato' if 'install ok installed' in testo else 'non installato'}")

    print("-" * 78 + "\nSERVIZI DELLA STAZIONE (unità systemd che lanciano main.py)")
    trovati = False
    cartella_unita = "/etc/systemd/system"
    for nome in sorted(os.listdir(cartella_unita)) if os.path.isdir(cartella_unita) else []:
        p = os.path.join(cartella_unita, nome)
        if nome.endswith(".service") and os.path.isfile(p) and "main.py" in leggi_testo(p):
            trovati = True
            utente = next((r.split("=", 1)[1] for r in leggi_testo(p).splitlines() if r.strip().startswith("User=")), "root (nessun User=)")
            print(f"{nome:<32} attivo: {esegui(['systemctl', 'is-active', nome])[1]:<9} "
                  f"abilitato: {esegui(['systemctl', 'is-enabled', nome])[1]:<9} utente: {utente}")
    if not trovati:
        print("(nessuna)")
    if os.geteuid() == 0:
        codice, testo = esegui(["crontab", "-l", "-u", "root"])
        righe = [r for r in testo.splitlines() if "reboot" in r and not r.strip().startswith("#")]
        print(f"crontab root       {' | '.join(righe) or '(nessun riavvio programmato)'}")

    print("-" * 78 + "\nPROVA")
    stato = carica_stato()
    print(f"Prova in corso     {'SÌ, ciclo %s di %s' % (stato.get('ciclo'), stato.get('cicli_totali')) if stato else 'no'}")
    print(f"Servizio di prova  {'installato' if os.path.exists(PERCORSO_UNITA) else 'non installato'}")
    print("=" * 78)


def avvia_ciclo(stato, strato):
    """Programma la Strato, abilita il ciclo e spegne la Raspberry.
    Con stato['a_secco'] scrive e rilegge i parametri ma non spegne nulla."""
    stato["ciclo"] = stato.get("ciclo", 0) + 1
    t = time.time()
    attesa = stato["attesa"]
    if stato.get("allinea_min"):
        spento, marca = calcola_spento_allineato(t, stato["allinea_min"] * 60, stato["anticipo"], attesa)
    else:
        spento, marca = stato["spento_fisso"], None
    stato.update({"spento": spento, "marca": marca})

    sinc = ora_sincronizzata()
    log(f"Ciclo {stato['ciclo']}/{stato['cicli_totali']} ({strato.descrizione}): attesa {attesa} s, "
        f"spento {spento} s" + (f", marca {hms(marca)} con anticipo {stato['anticipo']} s" if marca else "")
        + ("" if sinc else "  [ATTENZIONE: orologio non sincronizzato NTP]"))
    if spento > 3600:
        log(f"Nota: spento {spento} s = {spento / 60:.0f} min")

    letti = strato.imposta(attesa, spento)
    log(f"Parametri scritti e riletti dalla Strato: attesa {letti[0]} s, spento {letti[1]} s")
    if letti != (attesa, spento):
        raise RuntimeError(f"la Strato non ha accettato i valori (riletti {letti})")

    if stato.get("a_secco"):
        strato.imposta(FABBRICA_ATTESA, FABBRICA_SPENTO)
        log(f"Prova a secco: nessuno spegnimento. Ripristinati i valori di fabbrica "
            f"({FABBRICA_ATTESA} s / {FABBRICA_SPENTO} s).")
        return

    salva_stato(stato)
    os.sync()
    t_abil = time.time()
    strato.avvia()                                     # da qui il conto alla rovescia è partito
    stato["abilitato_alle"] = t_abil
    stato["risveglio_previsto"] = t_abil + attesa + spento
    salva_stato(stato)
    log(f"Ciclo avviato alle {hms(t_abil)}: taglio corrente alle {hms(t_abil + attesa)}, "
        f"riaccensione prevista alle {hms(stato['risveglio_previsto'])}. Spengo il sistema.")
    os.sync()
    spegni_sistema()


def cmd_ciclo(a):
    if not a.a_secco:
        richiedi_root()
    if a.attesa < ATTESA_MINIMA:
        print(f"--attesa deve essere almeno {ATTESA_MINIMA} s (la Raspberry deve spegnersi prima del taglio).")
        sys.exit(1)
    if not a.allinea and not (1 <= a.spento <= 99999):
        print("--spento deve essere tra 1 e 99999 s.")
        sys.exit(1)
    if carica_stato() and not a.a_secco:
        print("C'è già una prova in corso (stato_test_strato.json). Usa 'annulla' prima di iniziarne un'altra.")
        sys.exit(1)
    strato = scegli_backend(a.backend)
    if strato is None:
        print("Nessuna via per programmare la Strato (né /sys/class/stratopi né /dev/ttySOFT0). Vedi 'info' e LEGGIMI.")
        sys.exit(1)
    for nome in os.listdir("/etc/systemd/system") if os.path.isdir("/etc/systemd/system") else []:
        p = os.path.join("/etc/systemd/system", nome)
        if nome.endswith(".service") and nome != NOME_UNITA and os.path.isfile(p) and "main.py" in leggi_testo(p) \
                and esegui(["systemctl", "is-active", nome])[1] == "active":
            log(f"Avviso: il servizio {nome} è attivo e girerà ad ogni riaccensione "
                f"(per fermarlo durante la prova: sudo systemctl disable --now {nome})")
    stato = {
        "backend": strato.chiave, "attesa": a.attesa, "spento_fisso": a.spento,
        "allinea_min": a.allinea, "anticipo": a.anticipo, "cicli_totali": a.ripeti,
        "pausa": a.pausa, "ciclo": 0, "a_secco": a.a_secco,
    }
    if not a.a_secco:
        installa_unita()
    try:
        avvia_ciclo(stato, strato)
    except Exception as e:
        log(f"ERRORE: {e}. Prova interrotta.")
        if not a.a_secco:
            rimuovi_unita()
            if os.path.exists(FILE_STATO):
                os.remove(FILE_STATO)
        sys.exit(1)


def cmd_dopo_riavvio(a):
    up_inizio = uptime_s()                 # il primo dato: quanto dopo l'avvio del kernel parte lo script
    stato = carica_stato()
    if not stato:
        log("Avvio: nessuna prova in corso, rimuovo il servizio di prova.")
        rimuovi_unita()
        return

    # Attesa della sincronizzazione dell'orologio: senza, i tempi in ora locale non sono affidabili.
    up_sync = None
    limite = time.monotonic() + ATTESA_SYNC_MAX_S
    while time.monotonic() < limite:
        if ora_sincronizzata():
            up_sync = uptime_s()
            break
        time.sleep(1)
    adesso, up = time.time(), uptime_s()
    avvio_kernel = adesso - up
    if up_sync is not None:
        orologio = "NTP"
    elif rtc_presente():
        orologio = "solo RTC"
    else:
        orologio = "NON SINCRONIZZATO (tempi inaffidabili)"

    previsto = stato.get("risveglio_previsto")
    ritardo = None if previsto is None else round(avvio_kernel - previsto, 1)
    pronto = None if up_sync is None else avvio_kernel + up_sync
    margine = None if (pronto is None or not stato.get("marca")) else round(stato["marca"] - pronto, 1)

    strato = scegli_backend(stato.get("backend", "auto"))
    try:
        dopo = strato.parametri() if strato else "backend non disponibile dopo il riavvio"
    except Exception as e:
        dopo = f"errore lettura: {e}"

    riga = {
        "ciclo": stato.get("ciclo"), "backend": stato.get("backend"),
        "attesa_s": stato.get("attesa"), "spento_s": stato.get("spento"),
        "abilitato_alle": hms(stato.get("abilitato_alle")), "risveglio_previsto": hms(previsto),
        "avvio_kernel": hms(avvio_kernel), "ritardo_risveglio_s": ritardo,
        "script_avviato_dopo_s": round(up_inizio, 1),
        "ora_sincronizzata_dopo_s": None if up_sync is None else round(up_sync, 1),
        "marca": hms(stato.get("marca")) if stato.get("marca") else "",
        "pronto_prima_della_marca_s": margine, "orologio": orologio,
        "parametri_dopo_riavvio": json.dumps(dopo, ensure_ascii=False),
    }
    nuovo = not os.path.exists(FILE_CSV)
    with open(FILE_CSV, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLONNE_CSV, delimiter=";")
        if nuovo:
            w.writeheader()
        w.writerow(riga)
    log(f"Riacceso: ciclo {riga['ciclo']}, kernel avviato alle {riga['avvio_kernel']} "
        f"(previsto {riga['risveglio_previsto']}, scarto {ritardo} s), script dopo {riga['script_avviato_dopo_s']} s, "
        f"orologio {orologio} dopo {riga['ora_sincronizzata_dopo_s']} s"
        + (f", pronto {margine} s prima della marca {riga['marca']}" if margine is not None else "")
        + f". Parametri Strato ora: {dopo}")

    if stato["ciclo"] < stato["cicli_totali"]:
        log(f"Prossimo ciclo tra {stato['pausa']} s (per fermare la prova: sudo python3 '{os.path.abspath(__file__)}' annulla)")
        time.sleep(stato["pausa"])
        stato = carica_stato()             # 'annulla' nel frattempo lo cancella
        if not stato:
            log("Prova annullata durante la pausa.")
            return
        if strato is None:
            log("ERRORE: Strato non raggiungibile, prova interrotta.")
            rimuovi_unita()
            os.remove(FILE_STATO)
            return
        try:
            avvia_ciclo(stato, strato)
        except Exception as e:
            log(f"ERRORE: {e}. Prova interrotta.")
            rimuovi_unita()
            if os.path.exists(FILE_STATO):
                os.remove(FILE_STATO)
    else:
        log("Prova completata.")
        rimuovi_unita()
        os.remove(FILE_STATO)
        cmd_riepilogo(None)


def cmd_annulla(a):
    richiedi_root()
    stato = carica_stato()
    rimuovi_unita()
    if os.path.exists(FILE_STATO):
        os.remove(FILE_STATO)
    strato = scegli_backend(stato.get("backend", "auto") if stato else "auto")
    if strato:
        try:
            strato.disattiva()
            strato.imposta(FABBRICA_ATTESA, FABBRICA_SPENTO)
            log(f"Strato: ciclo disabilitato e valori di fabbrica ripristinati ({strato.parametri()})")
        except Exception as e:
            log(f"Strato: ripristino non riuscito ({e})")
    log("Prova annullata." + (" Se un ciclo era già partito, la Strato potrebbe spegnere comunque la Raspberry "
                               "(non è documentato se la disabilitazione lo ferma)." if stato else ""))


def cmd_riepilogo(a):
    if not os.path.exists(FILE_CSV):
        print("Nessun ciclo registrato.")
        return
    with open(FILE_CSV, encoding="utf-8") as f:
        righe = list(csv.DictReader(f, delimiter=";"))
    col = [("ciclo", "cic"), ("spento_s", "spento"), ("risveglio_previsto", "previsto"), ("avvio_kernel", "kernel"),
           ("ritardo_risveglio_s", "scarto"), ("script_avviato_dopo_s", "script"),
           ("ora_sincronizzata_dopo_s", "sync"), ("marca", "marca"), ("pronto_prima_della_marca_s", "margine"),
           ("orologio", "orologio")]
    print("  ".join(f"{t:>9}" for _, t in col))
    for r in righe:
        print("  ".join(f"{str(r.get(k, ''))[:9]:>9}" for k, _ in col))
    print("scarto = kernel - previsto (s); script/sync = secondi dall'avvio del kernel; "
          "margine = secondi di anticipo sulla marca a orologio sincronizzato")


def main(argv=None):
    p = argparse.ArgumentParser(description="Prova dello spegnimento temporizzato della Raspberry con la Strato Pi Base.")
    sub = p.add_subparsers(dest="comando", required=True)
    sub.add_parser("info", help="solo lettura: stato di Strato, orologio, servizi")
    c = sub.add_parser("ciclo", help="avvia uno o più cicli di spegnimento e riaccensione")
    c.add_argument("--spento", type=int, default=120, help="secondi di spegnimento (default 120; ignorato con --allinea)")
    c.add_argument("--attesa", type=int, default=30, help="secondi tra l'avvio del ciclo e il taglio della corrente (default 30)")
    c.add_argument("--allinea", type=int, default=0, metavar="MIN",
                   help="calcola lo spegnimento per essere pronti --anticipo s prima del prossimo multiplo di MIN minuti")
    c.add_argument("--anticipo", type=int, default=180, help="con --allinea: secondi di anticipo sulla marca (default 180)")
    c.add_argument("--ripeti", type=int, default=1, help="numero di cicli consecutivi (default 1)")
    c.add_argument("--pausa", type=int, default=60, help="secondi di attesa dopo ogni riaccensione prima del ciclo successivo (default 60)")
    c.add_argument("--backend", choices=["auto", "sysfs", "seriale"], default="auto")
    c.add_argument("--a-secco", action="store_true", help="scrive e rilegge i parametri ma non spegne nulla")
    sub.add_parser("dopo-riavvio", help="(automatico) misure dopo la riaccensione")
    sub.add_parser("annulla", help="ferma la prova in corso e ripristina i valori di fabbrica")
    sub.add_parser("riepilogo", help="tabella dei cicli eseguiti")
    a = p.parse_args(argv)
    {"info": cmd_info, "ciclo": cmd_ciclo, "dopo-riavvio": cmd_dopo_riavvio,
     "annulla": cmd_annulla, "riepilogo": cmd_riepilogo}[a.comando](a)


if __name__ == "__main__":
    main()
