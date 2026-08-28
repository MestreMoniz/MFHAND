import serial
import time

# =========================================================
# CONFIGURAÇÃO
# =========================================================
PORTA = "COM4"   # <-- ALTERA
BAUDRATE = 115200
FICHEIRO = "dados_prbs.csv"

# =========================================================
# ABRIR PORTA SERIAL
# =========================================================
try:
    ser = serial.Serial(PORTA, BAUDRATE, timeout=1)
except Exception as e:
    print("Erro ao abrir porta:", e)
    print("Fecha o Serial Monitor ou outro programa.")
    exit()

time.sleep(2)

print(f"Ligado à porta {PORTA}")
print("A gravar dados...\n")

# =========================================================
# HEADER ESPERADO
# =========================================================
header_escrito = False
NUM_COLUNAS = 6

# =========================================================
# ABRIR FICHEIRO
# =========================================================
with open(FICHEIRO, "w") as f:

    try:
        while True:

            linha = ser.readline().decode(errors="ignore").strip()

            if not linha:
                continue

            print(linha)

            # =====================================================
            # AUTOSTOP
            # =====================================================
            if "Fim do teste" in linha:
                print("\n✔ Teste terminado automaticamente")
                break

            # =====================================================
            # IGNORAR COMENTÁRIOS
            # =====================================================
            if linha.startswith("#"):
                continue

            # =====================================================
            # DETETAR HEADER DO ARDUINO
            # =====================================================
            if "tempo_ms" in linha and not header_escrito:
                f.write(linha + "\n")
                header_escrito = True
                print("✔ Header detectado e escrito")
                continue

            # =====================================================
            # VALIDAR DADOS
            # =====================================================
            partes = linha.split(",")

            if len(partes) != NUM_COLUNAS:
                print("⚠️ Linha ignorada (colunas inválidas):", linha)
                continue

            # opcional: validar números
            try:
                [float(x) for x in partes]
            except:
                print("⚠️ Linha ignorada (dados inválidos):", linha)
                continue

            # =====================================================
            # ESCREVER
            # =====================================================
            f.write(linha + "\n")
            f.flush()

    except KeyboardInterrupt:
        print("\n⚠️ Parado manualmente")

# =========================================================
# FECHAR
# =========================================================
ser.close()

print(f"\n✔ Dados guardados em: {FICHEIRO}")
print("Ligação serial fechada")