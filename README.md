# Gts

Codici dei progetti Green Tech Solution.

## WaterStation

Stazioni di monitoraggio marino (Raspberry Pi su Strato Pi Base, sonda Rika RK500-09,
sensore di torbidità RK500-07, correntometro Aanderaa 4420).

- `WaterStation/Problema inverno 2026/` — spegnimento temporizzato della Raspberry tramite
  Strato Pi Base per ridurre i consumi invernali:
  - `test_strato/test_temporizzazione_strato.py` — prova della temporizzazione della Strato;
  - `main_temporizzato/main.py` — main della stazione con temporizzazione;
  - `LEGGIMI_codici.txt` — prerequisiti, procedura di prova e installazione.

### Scaricare i codici su una Raspberry

```bash
cd ~/Desktop
git clone https://github.com/oliveeen/Gts.git
cd "Gts/WaterStation/Problema inverno 2026"
```

Per aggiornare in seguito: `cd ~/Desktop/Gts && git pull`.
