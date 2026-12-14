# -*- coding: utf-8 -*-
"""
================================================================================
 INTERFACE (PySide6/Qt) — Controlador de Temperatura (ESP32)
 VERSÃO SÓ-SERIAL (lê o ESP32 pela porta USB)
 --------------------------------------------------------------------------------

 Requisitos:
     pip install pyside6 pyserial matplotlib
 Executar:
     python interface_controlador_pyside6.py

 Protocolo (serial): G <slope>  S <destino>  A  M <V>  O  H  X <txt>  V0  T<ms>
 Telemetria CSV: o firmware v3.3 manda 14 colunas, uma linha por ciclo de
 controle (1 s). 
 O t_ms GRAVADO é relativo ao clique em "Gravar CSV" (começa em 0 e avança de
 1 em 1 s); o t_ms que vem do firmware, usado no gráfico, continua sendo o
 tempo desde o boot.

 Limites dos campos: destino de 300 a 580 K, taxa da rampa de
 0,1 a 14 K/min e saída manual de 0 a 21,8 V. Um valor fora da faixa é
 limitado ao extremo, com aviso, antes de ser enviado.

 LOGO: coloque um arquivo "logo_FEI.png" na mesma pasta deste script.
       Se não existir, o cabeçalho simplesmente não mostra logo nenhum.
================================================================================
"""

import os
import sys
import time
os.environ.setdefault("QT_API", "pyside6")     # o matplotlib usa PySide6

from PySide6 import QtWidgets
from PySide6.QtCore import Qt, QThread, Signal

import serial
import serial.tools.list_ports

import matplotlib
matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

BAUD = 115200
SLOPE_MIN, SLOPE_MAX = 0.1, 14.0          # taxa da rampa aceita (K/min) — igual ao firmware
TEMP_MIN, TEMP_MAX = 300.0, 580.0         # faixa de destino (K)
U_MIN_V, U_MAX_V = 0.0, 21.8              # faixa da saída em modo manual (V) — igual ao U_MAX do firmware
PERIODO_TELEMETRIA_MS = 1000              # uma linha por ciclo de controle (Ts = 1 s)


VREF_DAC = 3.30

# ---------------------------------------------------------------- telemetria
#
# Se um dia aparecer um firmware com outra largura, basta acrescentar uma
# entrada aqui — nada mais no arquivo precisa mudar.
CSV_LAYOUTS = {
    # v3.2: todos os sinais internos do controlador
    32: ['t_ms', 'setpoint_K', 'Tref_K', 'Tref_f_K', 'temp_K', 'temp_C',
         'T_filt_K', 'T_estab_K', 'Vsched_V', 'V0_V', 'Kp', 'Ki', 'Kd',
         'erro_K', 'P_V', 'I_V', 'D_V', 'u_pid_V', 'integral', 'u_unsat_V',
         'u_V', 'dac', 'sat', 'deriva_pct', 'estavel', 'acomodado',
         'corrente_A', 'potencia_W', 'v_r8_V', 'falha', 'modo', 'evt'],
    # v5_1: base + status + canais do transistor
    20: ['t_ms', 'setpoint_K', 'Tref_K', 'temp_K', 'temp_C', 'u_V', 'V0_V',
         'dac', 'corrente_A', 'potencia_W', 'falha', 'modo', 'estavel', 'evt',
         'v_coletor', 'v_aquecedor', 'p_aquecedor', 'v_ce', 'p_transistor',
         'vdac_V'],
    # v2: base + status
    14: ['t_ms', 'setpoint_K', 'Tref_K', 'temp_K', 'temp_C', 'u_V', 'V0_V',
         'dac', 'corrente_A', 'potencia_W', 'falha', 'modo', 'estavel', 'evt'],
    # firmware antigo
    10: ['t_ms', 'setpoint_K', 'Tref_K', 'temp_K', 'temp_C', 'u_V', 'V0_V',
         'dac', 'corrente_A', 'potencia_W'],
}
# união de tudo que pode aparecer, para o resto do código poder perguntar por
# qualquer chave sem precisar saber qual firmware está do outro lado
CSV_TODAS = []
for _k in (32, 20, 14, 10):
    for _c in CSV_LAYOUTS[_k]:
        if _c not in CSV_TODAS:
            CSV_TODAS.append(_c)


CSV_INTEIROS = {'t_ms', 'dac', 'sat', 'estavel', 'acomodado', 'falha', 'modo', 'evt'}

def fmt_csv(chave, valor):
    if valor is None:
        return ""
    if chave in CSV_INTEIROS:
        return f"{valor:.0f}"
    return f"{valor:.5f}" if chave in ('corrente_A', 'v_r8_V') else f"{valor:.4f}"

MODOS = {0: "OCIOSO", 1: "AUTOMÁTICO", 2: "MANUAL"}


# Cores do ponto indicador das etiquetas do cabeçalho.
PONTO = {
    "on":   "#4ec07d",    # verde    — conectado / automático
    "off":  "#f2705f",    # vermelho — desconectado / erro
    "wait": "#e8b23a",    # âmbar    — ocioso ou manual
    "na":   "#8a97a8",    # cinza    — ainda sem informação
}

# Tamanho da bolinha, em px. 
PONTO_PX = 15
XSCALES = [5, 10, 20, 40, 80, 120]        # janelas de tempo (min)
LOGO_FILE = "logo_FEI.png" 
ICON_FILE = "icone.ico"          


def pastas_de_recurso():
    """Pastas onde procurar arquivos auxiliares (o logo), em ordem de prioridade.

    Rodando o .py direto, é simplesmente a pasta do script. Dentro de um
    executável do PyInstaller a conta é outra, e esse é o detalhe que quebrava
    o logo: `__file__` passa a apontar para a pasta TEMPORÁRIA onde o .exe se
    descompacta, e não para onde o .exe está. Então procuramos em dois lugares:

      1) a pasta do próprio .exe  -> deixa trocar o logo sem recompilar
      2) sys._MEIPASS             -> a cópia embutida no executável no build

    A ordem importa: um arquivo colocado ao lado do .exe tem precedência sobre
    o que foi embutido, o que permite a cada laboratório usar o seu logo sem
    precisar gerar um executável novo.
    """
    if getattr(sys, "frozen", False):              # rodando como .exe
        pastas = [os.path.dirname(os.path.abspath(sys.executable))]
        meipass = getattr(sys, "_MEIPASS", None)   # só existe no modo --onefile
        if meipass:
            pastas.append(meipass)
        return pastas
    return [os.path.dirname(os.path.abspath(__file__))]


def caminho_recurso(nome):
    """Devolve o caminho do arquivo auxiliar, ou None se ele não existir."""
    for pasta in pastas_de_recurso():
        caminho = os.path.join(pasta, nome)
        if os.path.exists(caminho):
            return caminho
    return None


def parse_csv_line(line):
    line = line.strip()
    if not line or line.startswith('#') or line.startswith('DBG'):
        return None
    parts = line.split(',')
    n = len(parts)
    if n in CSV_LAYOUTS:
        chaves = CSV_LAYOUTS[n]
    else:
        # largura desconhecida: usa o maior layout que cabe inteiro na linha
        cabe = [k for k in sorted(CSV_LAYOUTS, reverse=True) if k <= n]
        if not cabe:
            return None
        chaves = CSV_LAYOUTS[cabe[0]]
    try:
        vals = [float(p) for p in parts[:len(chaves)]]
    except ValueError:
        return None
    d = dict(zip(chaves, vals))
    d['_layout'] = chaves          # de que versão veio esta linha
    for k in CSV_TODAS:
        d.setdefault(k, None)
    return d


# ---------------------------------------------------------------- estilo (QSS)
QSS = """
QMainWindow, QWidget#body { background: #f4f6fa; }
QFrame#header { background: #023260; }
QLabel#title { color: #e7ecf5; font-size: 15px; font-weight: 700; }
QFrame.card { background: #ffffff; border: 1.5px solid #e6e9ef; border-radius: 5px; }
QLabel.h { color: #7b8494; font-size: 11px; font-weight: 700;}
QLabel { color: #1a2030; font-size: 13px; }
QLabel#tbig { color: #02325f; font-size: 26px; font-weight: 800; }
QLabel.muted { color: #5b6472; font-size: 12px; }
QLineEdit { background: #ffffff; border: 2px solid #cfd6e0; border-radius: 5px;
    padding: 5px 9px; font-size: 13px; color: #1a2030; }
QLineEdit:focus { border-color: #3a5f82; }
QLineEdit:disabled { background: #f0f2f5; color: #9aa2ae; }
QComboBox { background: #ffffff; color: #1a2030; border: 1.5px solid #cfd6e0; border-radius: 5px;
    padding: 4px 8px; font-size: 13px; min-width: 90px; }
QComboBox:disabled { background: #f0f2f5; color: #9aa2ae; }
QComboBox QLineEdit { background: #ffffff; color: #1a2030; border: 0; }
QComboBox QAbstractItemView { background: #ffffff; color: #1a2030;
    selection-background-color: #02325f; selection-color: #ffffff; outline: 0; }

/* As regras do botao primario NAO estao aqui: elas vem do bloco ESTILO_BOTAO,
   logo abaixo do QSS, e sao concatenadas no fim. Assim da para alternar entre
   os dois estilos trocando uma letra, sem caçar regra espalhada pelo arquivo. */

QPushButton#ghost { background: #eef2f8; color: #2d3547; border: 1px solid #dbe1ea;
    border-radius: 5px; padding: 8px 16px; font-size: 13px; font-weight: 600; }
QPushButton#ghost:hover    { background: #e1e6ec; border: 1px solid #b8c6d2; }
QPushButton#ghost:pressed  { background: #ccd6df; border: 1px solid #9fb1c2; }
QPushButton#ghost:disabled { color: #aab2bf; }

QPushButton#refresh { background: #eef2f8; color: #02325f; border: 1px solid #dbe1ea;
    border-radius: 5px; padding: 6px 0px;
    font-size: 14px; font-weight: 600; }
QPushButton#refresh:hover    { background: #e1e6ec; border: 1px solid #b8c6d2; }
QPushButton#refresh:pressed  { background: #ccd6df; border: 1px solid #9fb1c2; }
QPushButton#refresh:disabled { color: #aab2bf; }

QPushButton#rec { background: #ffffff; color: #c8402f; border: 1px solid #e6b3ab;
    border-radius: 5px; padding: 6px 12px; font-size: 12px; font-weight: 600; }
QPushButton#rec:hover   { background: #fbf2f0; }
QPushButton#rec:pressed { background: #f4e3df; }
QPushButton.xs { background: #ffffff; color: #5b6472; border: 1px solid #d7dce3;
    border-radius: 5px; padding: 3px 8px; font-size: 11px; }
QPushButton.xs:hover   { background: #e1e6ec; }
QPushButton.xs:checked { background: #0f5aa8; color: #d1d4d7; border: 1px solid #2f3a4a; }
/* Etiquetas de estado do cabecalho: ponto colorido + legenda, sem moldura.
   O ponto leva a cor do estado (dicionario PONTO, no codigo) e a legenda fica
   num cinza claro neutro. E a convencao de painel de instrumento: o LED
   sinaliza, a legenda so nomeia. Resolve tambem a legibilidade — texto colorido
   forte sobre o navy do cabecalho cansa de ler, um ponto colorido nao.
   A altura depende do alinhamento no layout: veja o Qt.AlignVCenter la no
   _build, sem ele o QHBoxLayout estica o rotulo ate o topo e o rodape. */
QLabel#status { color: #dbe3ec; background: transparent; border: 0;
    padding: 0px 2px; font-size: 12px; font-weight: 700; }

/* faixa de alarme de falha do sensor */
QFrame#alarm { background: #c8402f; border: 0; }
QLabel#alarmtxt { color: #ffffff; font-size: 13px; font-weight: 700; }

/* indicador de estabilizacao dentro do cartao STATUS */
QLabel#stab_on  { color: #1c9d63; background: #e6f6ee; border: 1px solid #bfe6d1;
    border-radius: 5px; padding: 5px 10px; font-size: 12px; font-weight: 700; }
QLabel#stab_off { color: #7b8494; background: #f2f4f7; border: 1px solid #e2e6ec;
    border-radius: 5px; padding: 5px 10px; font-size: 12px; }

/* abas de modo de trabalho */
/* O 'top' negativo puxa a moldura para cima, de modo que a aba selecionada passe
   POR CIMA da borda superior dela — e por isso a aba ativa se funde com o painel
   em vez de ficar com um risco cinza embaixo. O valor tem de ser igual, em
   modulo, a espessura da borda: com 'border: 2px' e 'top: -1px' sobra
   exatamente 1 px aparecendo. Se um dia mexer na espessura, mexa aqui junto. */
QTabWidget::pane { background: #ffffff; border: 2px solid #e6e9ef; border-radius: 5px;
    top: -2px; }
QTabBar::tab { background: #eef2f8; color: #5b6472; border: 2px solid #dbe1ea;
    border-bottom: 0; border-top-left-radius: 8px; border-top-right-radius: 8px;
    padding: 7px 18px; font-size: 12px; font-weight: 600; margin-right: 3px; }
QTabBar::tab:selected { background: #ffffff; color: #1a2030; border-color: #e6e9ef; }
QTabBar::tab:disabled { color: #aab2bf; }
"""

# ---------------------------------------------------------- estilo do botao
# Troque a letra para alternar entre os dois esquemas. É a única linha que muda.
ESTILO_BOTAO = "B"        # "B" = azul médio preenchido | "D" = contorno navy

_BOTAO = {

# B — azul médio #0f5aa8. Mesma matiz do cabeçalho (209°), só mais claro, então
# continua se lendo como família do #02325f sem virar um bloco escuro na tela.
# O hover CLAREIA e o :pressed escurece; o :disabled precisa declarar o 'color',
# senão o texto fica branco herdado e some sobre o fundo claro.
"B": """
QPushButton#primary { background: #0f5aa8; color: #ffffff; border: 0; border-radius: 5px;
    padding: 8px 16px; font-size: 13px; font-weight: 600; }
QPushButton#primary:hover    { background: #1a6bbd; }
QPushButton#primary:pressed  { background: #0d4e92; }
QPushButton#primary:disabled { background: #ccd6e0; color: #6f7d8b; }
""",

# D — contorno navy sobre branco. Mais leve e mais com cara de instrumento, mas
# tem um efeito colateral: o Executar passa a ter quase o mesmo peso visual do
# Parar (Hold), e o Executar é o que liga o aquecedor. Por isso o esquema D
# também ALIVIA o #ghost — tira o preenchimento azulado dele — para que o
# contorno navy continue sendo o elemento mais forte da dupla.
"D": """
QPushButton#primary { background: #ffffff; color: #02325f; border: 2px solid #02325f;
    border-radius: 5px; padding: 7px 15px; font-size: 13px; font-weight: 700; }
QPushButton#primary:hover    { background: #e1e6ec; }
QPushButton#primary:pressed  { background: #ccd6df; }
QPushButton#primary:disabled { background: #f2f3f4; color: #9fb1c2; border: 2px solid #c6cfd8; }
QPushButton#ghost { background: #f7f9fb; color: #5b6472; border: 1px solid #dde3ea;
    border-radius: 5px; padding: 8px 16px; font-size: 13px; font-weight: 600; }
QPushButton#ghost:hover   { background: #eceff3; border: 1px solid #c6cfd8; }
QPushButton#ghost:pressed { background: #dfe4ea; border: 1px solid #b0bcc8; }
""",
}

# vem por último, então prevalece sobre qualquer regra de #primary acima
QSS = QSS + _BOTAO[ESTILO_BOTAO]


class SerialReader(QThread):
    """Lê a serial em segundo plano e emite cada linha já parseada."""
    got = Signal(dict)
    msg = Signal(str)        # linhas '#' do firmware (FALHA, ESTAVEL, EVENTO...)
    fail = Signal(str)

    def __init__(self, ser):
        super().__init__()
        self.ser = ser
        self.running = True

    def run(self):
        buf = b''
        while self.running:
            try:
                data = self.ser.read(256)
                if data:
                    buf += data
                    while b'\n' in buf:
                        raw, buf = buf.split(b'\n', 1)
                        txt = raw.decode('utf-8', errors='ignore').strip()
                        d = parse_csv_line(txt)
                        if d:
                            self.got.emit(d)
                        elif txt.startswith('#'):
                            self.msg.emit(txt)
                else:
                    self.msleep(10)
            except Exception as e:
                self.fail.emit(str(e))
                break

    def stop(self):
        self.running = False
        self.wait(600)


def card(title):
    fr = QtWidgets.QFrame()
    fr.setProperty("class", "card")
    fr.setAttribute(Qt.WA_StyledBackground, True)
    lay = QtWidgets.QVBoxLayout(fr)
    lay.setContentsMargins(12, 12, 12, 12)
    lay.setSpacing(8)
    if title:
        h = QtWidgets.QLabel(title)
        h.setProperty("class", "h")
        lay.addWidget(h)
    return fr, lay


class Main(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Controlador de Temperatura")
        self.resize(1040, 640)
        # Altura mínima: abaixo disto o cartão dos gráficos não cabe e o painel
        # de baixo (o do esforço) junto com a faixa "Escala" ficam cortados pela
        # borda. O Qt não impede o encolhimento sozinho porque o canvas do
        # matplotlib aceita encolher — então o limite tem de ser declarado aqui.
        self.setMinimumSize(900, 600)

        self.ser = None
        self.reader = None
        self.rec_file = None
        # Origem do tempo do ARQUIVO. É o t_ms da primeira amostra que chega
        # depois do clique em "Gravar CSV"; todas as linhas gravadas saem com
        # t_ms - rec_t0, então o arquivo começa em 0 e anda de 1 em 1 s.
        # A conta é feita aqui, e não no firmware, de propósito: zerar o relógio
        # do ESP32 no meio da sessão faria os gráficos (que usam o mesmo t_ms)
        # saltarem para trás. Assim o relógio do firmware segue intacto.
        self.rec_t0 = None
        self.xwin = 20
        self.t_ms0 = None
        self.tmin, self.temp, self.tref, self.setp = [], [], [], []
        self.rec_keys = None          # layout da telemetria em gravação
        self.acomodado = None         # 2o critério (coluna do firmware v3.2)
        self.falha = False            # falha de sensor reportada pelo firmware
        self.falha_cod = ""           # codigo hex da ultima mensagem '# FALHA MAX31865'
        self.estavel = False          # criterio de estabilizacao do firmware
        self.modo_fw = None           # 0 ocioso / 1 automatico / 2 manual

        self._build()

    # ------------------------------------------------------------------ UI
    def _build(self):
        body = QtWidgets.QWidget(); body.setObjectName("body")
        self.setCentralWidget(body)
        outer = QtWidgets.QVBoxLayout(body); outer.setContentsMargins(0, 0, 0, 0); outer.setSpacing(0)

        header = QtWidgets.QFrame(); header.setObjectName("header"); header.setFixedHeight(56)
        header.setAttribute(Qt.WA_StyledBackground, True)
        hl = QtWidgets.QHBoxLayout(header); hl.setContentsMargins(16, 0, 16, 0); hl.setSpacing(12)

        # logo da faculdade (opcional): arquivo LOGO_FILE na pasta do script
        logo = self._logo_widget()
        if logo is not None:
            hl.addWidget(logo)

        title = QtWidgets.QLabel("Controlador de Temperatura"); title.setObjectName("title")
        hl.addWidget(title); hl.addStretch(1)
        # O '0, Qt.AlignVCenter' é o que impede o QHBoxLayout de ESTICAR os
        # rótulos até a altura inteira do cabeçalho. Um QLabel entra no layout
        # com política vertical Preferred, e o layout o alonga para preencher a
        # faixa; com o alinhamento, ele recebe só a altura natural (texto mais
        # o padding do QSS) e fica centralizado. O 0 é o stretch horizontal.
        self.lbl_modo = QtWidgets.QLabel(); self.lbl_modo.setObjectName("status")
        hl.addWidget(self.lbl_modo, 0, Qt.AlignVCenter)
        hl.addSpacing(8)
        self.lbl_conn = QtWidgets.QLabel(); self.lbl_conn.setObjectName("status")
        hl.addWidget(self.lbl_conn, 0, Qt.AlignVCenter)
        self._status_hdr(self.lbl_modo, "na", "—")
        self._status_hdr(self.lbl_conn, "off", "desconectado")
        outer.addWidget(header)

        # faixa de ALARME de falha de sensor (fica oculta enquanto tudo está bem)
        self.alarm = QtWidgets.QFrame(); self.alarm.setObjectName("alarm")
        self.alarm.setAttribute(Qt.WA_StyledBackground, True); self.alarm.setFixedHeight(34)
        al = QtWidgets.QHBoxLayout(self.alarm); al.setContentsMargins(16, 0, 16, 0)
        self.lbl_alarm = QtWidgets.QLabel(""); self.lbl_alarm.setObjectName("alarmtxt")
        al.addWidget(self.lbl_alarm); al.addStretch(1)
        self.alarm.setVisible(False)
        outer.addWidget(self.alarm)

        content = QtWidgets.QHBoxLayout(); content.setContentsMargins(14, 14, 14, 14); content.setSpacing(14)
        outer.addLayout(content, 1)

        left = QtWidgets.QVBoxLayout(); left.setSpacing(12)
        left_w = QtWidgets.QWidget(); left_w.setLayout(left); left_w.setFixedWidth(340)
        content.addWidget(left_w)

        # -- Conexão --
        c1, l1 = card("CONEXÃO")
        rowp = QtWidgets.QHBoxLayout()
        self.cmb = QtWidgets.QComboBox()
        self.cmb.setEditable(True)                    # permite DIGITAR a porta (ex.: COM7)
        _p = self._ports()
        self.cmb.addItems(_p)
        if _p:
            self.cmb.setCurrentIndex(0)              # detecção OK -> já seleciona a 1ª
        else:
            self.cmb.setCurrentText("")             # vazia -> campo livre p/ digitar
        self.cmb.lineEdit().setPlaceholderText("selecione ou digite, ex.: COM7")
        self.btn_ref = QtWidgets.QPushButton("🔄"); self.btn_ref.setObjectName("refresh")
        self.btn_ref.setFixedWidth(38)
        self.btn_ref.setToolTip("Procurar as portas COM novamente")
        self.btn_ref.clicked.connect(self._refresh)
        self.btn_conn = QtWidgets.QPushButton("Conectar"); self.btn_conn.setObjectName("primary")
        self.btn_conn.clicked.connect(self._toggle_conn)
        rowp.addWidget(self.cmb, 1); rowp.addWidget(self.btn_ref); rowp.addWidget(self.btn_conn)
        l1.addLayout(rowp)
        left.addWidget(c1)

        # -- Modo de trabalho: AUTOMÁTICO (A) / MANUAL (M) em abas --
        self.tabs = QtWidgets.QTabWidget()

        # aba AUTOMÁTICO: rampa controlada PID
        tab_a = QtWidgets.QWidget(); la = QtWidgets.QVBoxLayout(tab_a)
        la.setContentsMargins(12, 12, 12, 12); la.setSpacing(8)
        f = QtWidgets.QFormLayout(); f.setLabelAlignment(Qt.AlignLeft); f.setSpacing(8)
        self.ed_dest = QtWidgets.QLineEdit("300")
        self.ed_slope = QtWidgets.QLineEdit("10")
        self._limitar_campo(self.ed_dest, TEMP_MIN, TEMP_MAX, "K", 2)
        self._limitar_campo(self.ed_slope, SLOPE_MIN, SLOPE_MAX, "K/min", 3)
        f.addRow("Temperatura de Destino (K)", self.ed_dest)
        f.addRow(f"Taxa da Rampa (K/min · máx {SLOPE_MAX:.0f})", self.ed_slope)
        la.addLayout(f)
        rowb = QtWidgets.QHBoxLayout()
        self.btn_exec = QtWidgets.QPushButton("▶  Executar"); self.btn_exec.setObjectName("primary")
        self.btn_stop = QtWidgets.QPushButton("■  Parar (Hold)"); self.btn_stop.setObjectName("ghost")
        self.btn_exec.clicked.connect(self._execute); self.btn_stop.clicked.connect(self._stop)
        rowb.addWidget(self.btn_exec); rowb.addWidget(self.btn_stop)
        la.addLayout(rowb)
        self.tabs.addTab(tab_a, "Automático")

        # aba MANUAL: tensão imposta direto no aquecedor, malha aberta
        tab_m = QtWidgets.QWidget(); lm = QtWidgets.QVBoxLayout(tab_m)
        lm.setContentsMargins(12, 12, 12, 12); lm.setSpacing(8)
        fm = QtWidgets.QFormLayout(); fm.setLabelAlignment(Qt.AlignLeft); fm.setSpacing(8)
        self.ed_u = QtWidgets.QLineEdit("0")
        self._limitar_campo(self.ed_u, U_MIN_V, U_MAX_V, "V", 3)
        fm.addRow(f"Saída (V · 0 a {U_MAX_V:.1f})", self.ed_u)
        lm.addLayout(fm)
        avi = QtWidgets.QLabel("Malha aberta: o PID não atua e não há limitador de taxa "
                               "na saída. Suba em degraus e não corte para zero com a "
                               "peça quente.")
        avi.setProperty("class", "muted"); avi.setWordWrap(True)
        lm.addWidget(avi)
        rowm = QtWidgets.QHBoxLayout()
        self.btn_manual = QtWidgets.QPushButton("Aplicar tensão"); self.btn_manual.setObjectName("primary")
        self.btn_idle = QtWidgets.QPushButton("Ocioso (saída 0)"); self.btn_idle.setObjectName("ghost")
        self.btn_manual.clicked.connect(self._apply_manual); self.btn_idle.clicked.connect(self._idle)
        rowm.addWidget(self.btn_manual); rowm.addWidget(self.btn_idle)
        lm.addLayout(rowm)
        self.tabs.addTab(tab_m, "Manual")

        left.addWidget(self.tabs)

        # -- Status --
        c3, l3 = card("STATUS")
        self.lbl_T = QtWidgets.QLabel("---- K"); self.lbl_T.setObjectName("tbig")
        l3.addWidget(self.lbl_T)
        g = QtWidgets.QGridLayout(); g.setHorizontalSpacing(14); g.setVerticalSpacing(4)
        self.lbl_vdac = QtWidgets.QLabel("—")
        self.lbl_I    = QtWidgets.QLabel("—")
        self.lbl_P    = QtWidgets.QLabel("—")
        self.lbl_run  = QtWidgets.QLabel("00:00:00")
        # Os rótulos dizem a NATUREZA de cada número, e isso não é preciosismo:
        # a corrente é a única grandeza elétrica medida de verdade; a saída do
        # DAC é exata (a menos do VREF) e é a que você compara com o multímetro.
        for r, (k, w) in enumerate([("Saída do DAC",       self.lbl_vdac),
                                    ("Corrente (medida)",  self.lbl_I),
                                    ("Potência",           self.lbl_P),
                                    ("Tempo",              self.lbl_run)]):
            cap = QtWidgets.QLabel(k); cap.setProperty("class", "muted")
            g.addWidget(cap, r, 0); g.addWidget(w, r, 1)
        l3.addLayout(g)

        # indicador de ESTABILIZAÇÃO (coluna 'estavel', firmware v2 em diante)
        self.lbl_stab = QtWidgets.QLabel("estabilização: —")
        self.lbl_stab.setObjectName("stab_off")
        self.lbl_stab.setAlignment(Qt.AlignCenter)
        l3.addWidget(self.lbl_stab)

        # Indicador de ACOMODAÇÃO TÉRMICA (coluna 'acomodado', firmware v3.2).
        # É o segundo critério: a temperatura estável E o comando parado. Num
        # patamar a temperatura sempre "parece" acomodada, porque a malha a
        # força ao setpoint; quem revela o equilíbrio térmico é o esforço.
        # Com firmware anterior ao v3.2 a coluna não vem e o rótulo some.
        self.lbl_acom = QtWidgets.QLabel("acomodação: —")
        self.lbl_acom.setObjectName("stab_off")
        self.lbl_acom.setAlignment(Qt.AlignCenter)
        self.lbl_acom.setVisible(False)
        l3.addWidget(self.lbl_acom)

        rowrec = QtWidgets.QHBoxLayout()
        self.btn_rec = QtWidgets.QPushButton("●  Gravar CSV"); self.btn_rec.setObjectName("rec")
        self.btn_rec.clicked.connect(self._toggle_rec)
        self.btn_evt = QtWidgets.QPushButton("Marcar evento"); self.btn_evt.setObjectName("ghost")
        self.btn_evt.clicked.connect(self._mark_event)
        rowrec.addWidget(self.btn_rec, 1); rowrec.addWidget(self.btn_evt, 1)
        l3.addLayout(rowrec)
        left.addWidget(c3)
        left.addStretch(1)

        # -- Gráfico: temperatura, referência e destino --
        c4, l4 = card("GRÁFICOS")
        self.fig = Figure(figsize=(5, 2.8), facecolor="#ffffff")
        self.ax = self.fig.add_subplot(111)
        self._style_axes()
        self.canvas = FigureCanvas(self.fig)
        (self.ln_temp,) = self.ax.plot([], [], color="#0f7b52", lw=1.8, label="T medida")
        (self.ln_tref,) = self.ax.plot([], [], color="#f0a500", lw=1.3, label="Referência")
        (self.ln_setp,) = self.ax.plot([], [], color="#a0a1a5", lw=1.0, ls="--", label="Destino")
        self._estilo_legenda(self.ax.legend(loc="upper left", fontsize=8,
                             facecolor="#ffffff", edgecolor="#9aa1a9", framealpha=1.0))

        l4.addWidget(self.canvas, 1)
        rowx = QtWidgets.QHBoxLayout(); rowx.setSpacing(5)
        rowx.addWidget(QtWidgets.QLabel("Escala:"))
        self.xs_group = QtWidgets.QButtonGroup(self)
        for v in XSCALES:
            b = QtWidgets.QPushButton(f"{v}"); b.setProperty("class", "xs"); b.setCheckable(True)
            b.clicked.connect(lambda _=False, val=v: self._set_xscale(val))
            if v == self.xwin:
                b.setChecked(True)
            self.xs_group.addButton(b); rowx.addWidget(b)
        rowx.addWidget(QtWidgets.QLabel("min")); rowx.addStretch(1)
        l4.addLayout(rowx)
        content.addWidget(c4, 1)

        self.setStyleSheet(QSS)
        self._enable_controls(False)

        # --- atalho de teste: F9 simula a falha de sensor --------------------
        # Serve para ver a faixa de alarme sem precisar de um sensor com defeito.
        # Nao interfere em nada enquanto a tecla nao for apertada; pode ficar no
        # arquivo ou ser apagada (esta linha mais o metodo _teste_falha).
        from PySide6.QtGui import QShortcut, QKeySequence
        QShortcut(QKeySequence("F9"), self, activated=self._teste_falha)

    def _teste_falha(self):
        """Liga/desliga a falha de sensor, passando pelo caminho DE VERDADE.

        Em vez de so ligar a flag na mao, manda para o _on_msg exatamente a
        linha que o firmware mandaria. Assim o teste tambem exercita a extracao
        do codigo hexadecimal da mensagem, que e a parte que pode quebrar sem
        ninguem perceber — a faixa apareceria igual, so que sem o codigo.
        """
        if self.falha:
            self.falha = False
            self.falha_cod = ""
            self._update_status_widgets()
        else:
            self._on_msg("# FALHA MAX31865 (0x04)")

    def _status_hdr(self, lbl, estado, texto):
        lbl.setText('<span style="color:%s; font-size:%dpx;">●</span> %s'
                    % (PONTO[estado], PONTO_PX, texto))

    def _logo_widget(self):
        """Devolve o QLabel com o logo, ou None se o arquivo não existir.

        Procura LOGO_FILE pelas pastas de caminho_recurso(), o que funciona
        tanto rodando o .py quanto dentro do executável. Formatos aceitos: os
        que o Qt lê (png, jpg, svg...). A altura é fixada em 38 px e a largura
        acompanha.
        """
        from PySide6.QtGui import QPixmap
        caminho = caminho_recurso(LOGO_FILE)
        if caminho is None:
            return None
        pm = QPixmap(caminho)
        if pm.isNull():
            return None
        lb = QtWidgets.QLabel()
        lb.setPixmap(pm.scaledToHeight(38, Qt.SmoothTransformation))
        lb.setFixedHeight(38)
        return lb

    def _style_axes(self, ax=None, xlabel="tempo (min)", ylabel="T (K)"):
        """Tema claro dos eixos. Sem argumentos, estiliza o gráfico principal."""
        principal = ax is None
        if principal:
            ax = self.ax
        ax.set_facecolor("#ffffff")
        ax.grid(True, color="#dfe3e8", lw=0.6)
        for s in ax.spines.values():
            s.set_color("#9aa1a9")
            s.set_linewidth(0.9)
        ax.tick_params(colors="#3b4149", labelsize=8)
        if xlabel:
            ax.set_xlabel(xlabel, color="#3b4149", fontsize=9)
        if ylabel:
            ax.set_ylabel(ylabel, color="#3b4149", fontsize=9)
        if principal:
            self.fig.tight_layout()

    def _estilo_legenda(self, leg):
        """Mesma caixa de legenda nos três painéis, para não divergirem."""
        leg.get_frame().set_linewidth(0.9)
        for t in leg.get_texts():
            t.set_color("#3b4149")
        return leg

    def _redesenha(self, forcado=False):
        self.canvas.draw_idle()

    # -------------------------------------------------------------- conexão
    def _ports(self):
        # 1) tenta o pyserial (quando funciona, traz também a descrição da porta)
        portas = []
        try:
            portas = [p.device for p in serial.tools.list_ports.comports()]
        except Exception:
            portas = []
        # 2) se vier vazio (comum no .exe), lê direto do Registro do Windows,
        #    que lista as portas COM ativas. Só usa a biblioteca padrão.
        if not portas:
            portas = self._ports_registro()
        return portas

    def _ports_registro(self):
        """Lista as portas COM lendo HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM."""
        lista = []
        try:
            import winreg
            chave = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                                   r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    _, valor, _ = winreg.EnumValue(chave, i)  # valor = "COM7", etc.
                    if valor:
                        lista.append(valor)
                    i += 1
                except OSError:
                    break
            winreg.CloseKey(chave)
        except Exception:
            pass
        # ordena por número da COM (COM3, COM5, COM7...)
        def _num(p):
            d = ''.join(c for c in p if c.isdigit())
            return int(d) if d else 0
        return sorted(set(lista), key=_num)

    def _refresh(self):
        atual = self.cmb.currentText()
        portas = self._ports()
        self.cmb.clear(); self.cmb.addItems(portas)
        if atual:
            self.cmb.setCurrentText(atual)

        if portas:
            plural = "s" if len(portas) > 1 else ""
            msg = "%d porta%s encontrada%s: %s" % (len(portas), plural, plural, ", ".join(portas))
        else:
            msg = "nenhuma porta COM encontrada"
        pos = self.btn_ref.mapToGlobal(self.btn_ref.rect().bottomLeft())
        QtWidgets.QToolTip.showText(pos, msg, self.btn_ref)

    def _toggle_conn(self):
        if self.ser is None:
            port = self.cmb.currentText().strip()
            if not port:
                QtWidgets.QMessageBox.warning(self, "Porta",
                    "Selecione ou digite a porta (ex.: COM7).")
                return
            try:
                self.ser = serial.Serial(port, BAUD, timeout=0.1)
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Erro ao conectar", str(e))
                self.ser = None
                return
            time.sleep(2.0)                        # aguarda reset do ESP32
            self.reader = SerialReader(self.ser)
            self.reader.got.connect(self._on_data)
            self.reader.msg.connect(self._on_msg)
            self.reader.fail.connect(self._on_fail)
            self.reader.start()
    
            for c in ("V0", f"T {PERIODO_TELEMETRIA_MS}"):
                self._send(c)
            self.t_ms0 = None
            self.tmin.clear(); self.temp.clear(); self.tref.clear(); self.setp.clear()
            self.falha = False; self.falha_cod = ""; self.estavel = False; self.modo_fw = None
            self.acomodado = None
            self._update_status_widgets()
            self.btn_conn.setText("Desconectar")
            self._status_hdr(self.lbl_conn, "on", "conectado")
            self._enable_controls(True)
        else:
            self._disconnect()

    def _disconnect(self):
        try:
            if self.reader:
                self.reader.stop(); self.reader = None
            if self.ser:
                self.ser.close(); self.ser = None
        except Exception:
            pass
        self.btn_conn.setText("Conectar")
        self._status_hdr(self.lbl_conn, "off", "desconectado")
        self._enable_controls(False)
        self._stop_rec()
        self.falha = False; self.falha_cod = ""; self.estavel = False; self.modo_fw = None
        self._update_status_widgets()

    def _send(self, cmd):
        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode("utf-8"))
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Erro ao enviar", str(e))

    def _enable_controls(self, on):
        for w in (self.btn_exec, self.btn_stop, self.btn_rec, self.ed_dest, self.ed_slope,
                  self.btn_manual, self.btn_idle, self.ed_u, self.btn_evt, self.tabs):
            w.setEnabled(on)

    # -------------------------------------------------------------- ações
    # ---------------------------------------------------- limites dos campos
    def _limitar_campo(self, ed, lo, hi, unidade, casas):
        """Prende o campo à faixa [lo, hi] (Quadro 8).

        O validador só deixa digitar números (vírgula ou ponto). A faixa é
        imposta quando o usuário sai do campo: um valor fora dela é trocado
        pelo extremo mais próximo, com um aviso junto ao campo.
        """
        from PySide6.QtCore import QRegularExpression
        from PySide6.QtGui import QRegularExpressionValidator
        ed.setValidator(QRegularExpressionValidator(
            QRegularExpression(r"^\d{0,3}([.,]\d{0,%d})?$" % casas), ed))
        ed.setToolTip(f"Faixa aceita: {self._fmt(lo)} a {self._fmt(hi)} {unidade}")
        ed.editingFinished.connect(lambda: self._ler_campo(ed, lo, hi, unidade))
        # 'limitado' marca que o valor do campo foi trocado pelo extremo e ainda
        # não foi visto pelo usuário; volta a False assim que ele edita o campo.
        ed.setProperty("limitado", False)
        ed.textEdited.connect(lambda _t: ed.setProperty("limitado", False))

    @staticmethod
    def _fmt(v):
        return f"{v:g}".replace(".", ",")

    def _ler_campo(self, ed, lo, hi, unidade):
        """Lê o campo e o limita à faixa. Devolve (valor, foi_limitado) ou
        (None, False) se o campo estiver vazio ou inválido."""
        try:
            v = float(ed.text().replace(",", "."))
        except ValueError:
            return None, False
        lim = min(max(v, lo), hi)
        if lim != v:
            ed.setText(self._fmt(lim))
            ed.setProperty("limitado", True)
            QtWidgets.QToolTip.showText(ed.mapToGlobal(ed.rect().bottomLeft()),
                f"Fora da faixa ({self._fmt(lo)} a {self._fmt(hi)} {unidade}): "
                f"limitado a {self._fmt(lim)} {unidade}", ed)
        return lim, bool(ed.property("limitado"))

    # -------------------------------------------------------------- ações
    def _execute(self):
        dest, lim_d = self._ler_campo(self.ed_dest, TEMP_MIN, TEMP_MAX, "K")
        slope, lim_s = self._ler_campo(self.ed_slope, SLOPE_MIN, SLOPE_MAX, "K/min")
        if dest is None or slope is None:
            QtWidgets.QMessageBox.warning(self, "Valores", "Digite números válidos.")
            return
        if lim_d or lim_s:
            self.ed_dest.setProperty("limitado", False)
            self.ed_slope.setProperty("limitado", False)
            # O valor digitado estava fora da faixa e foi trocado pelo extremo.
            # Nada é enviado: o usuário vê o valor corrigido e confirma
            # clicando de novo em Executar.
            QtWidgets.QMessageBox.information(self, "Valores limitados",
                f"Valores fora da faixa foram limitados ao extremo:\n"
                f"destino de {self._fmt(TEMP_MIN)} a {self._fmt(TEMP_MAX)} K, "
                f"taxa da rampa de {self._fmt(SLOPE_MIN)} a {self._fmt(SLOPE_MAX)} K/min.\n"
                f"Confira e clique em Executar novamente.")
            return
        self._send(f"G {slope:.3f}"); self._send(f"S {dest:.2f}"); self._send("A")

    def _stop(self):
        self._send("H")

    def _apply_manual(self):
        u, lim = self._ler_campo(self.ed_u, U_MIN_V, U_MAX_V, "V")
        if u is None:
            QtWidgets.QMessageBox.warning(self, "Valores", "Digite um número válido.")
            return
        if lim:
            self.ed_u.setProperty("limitado", False)
            QtWidgets.QMessageBox.information(self, "Saída limitada",
                f"A saída foi limitada à faixa de {self._fmt(U_MIN_V)} a "
                f"{self._fmt(U_MAX_V)} V.\nConfira e clique em Aplicar tensão novamente.")
            return
        self._send(f"M {u:.3f}")

    def _idle(self):
        self._send("O")

    def _mark_event(self):
        txt, ok = QtWidgets.QInputDialog.getText(self, "Marcar evento",
                    "Descrição do evento (vai para o log):")
        if ok:
            self._send(f"X {txt.strip()}")

    def _set_xscale(self, v):
        self.xwin = v

    # -------------------------------------------------------------- gravação
    def _toggle_rec(self):
        if self.rec_file is None:
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Gravar CSV",
                        "registro_temperatura.csv", "CSV (*.csv)")
            if not path:
                return
            self.rec_file = open(path, "w", encoding="utf-8")
            # O cabeçalho NÃO é escrito aqui: ele só pode ser escrito quando a
            # primeira amostra chegar, porque é ela que diz qual firmware está
            # do outro lado e, portanto, quais colunas o arquivo vai ter. Era
            # exatamente isso que faltava antes — o cabeçalho saía fixo e podia
            # acabar descrevendo colunas diferentes das que estavam sendo
            # gravadas.
            self.rec_keys = None
            self.rec_t0 = None          # a 1a amostra que chegar vira o t = 0
            self.btn_rec.setText("■  Parar gravação")
        else:
            self._stop_rec()

    def _stop_rec(self):
        if self.rec_file:
            try:
                self.rec_file.close()
            except Exception:
                pass
            self.rec_file = None
            self.rec_t0 = None
            self.rec_keys = None
            self.btn_rec.setText("●  Gravar CSV")

    # -------------------------------------------------------------- dados
    def _on_msg(self, txt):
        """Linhas '#' do firmware. Serve para pegar o CÓDIGO da falha do MAX31865,
        que diz a natureza do problema (0x04/0x10 = circuito aberto, 0x80 = limite
        alto de RTD). A coluna 'falha' do CSV diz SE há falha; esta mensagem diz QUAL."""
        if "FALHA MAX31865" in txt:
            cod = ""
            if "(0x" in txt:
                cod = txt.split("(0x", 1)[1].split(")", 1)[0]
            self.falha_cod = cod
            self.falha = True
            self._update_status_widgets()

    def _update_status_widgets(self):
        """Reflete falha / estabilização / modo nos widgets."""
        # --- faixa de alarme de falha do sensor ---
        if self.falha:
            cod = f"  (código 0x{self.falha_cod})" if self.falha_cod else ""
            self.lbl_alarm.setText(
                "FALHA NO SENSOR DE TEMPERATURA" +cod +
                ". Saída desligada pelo firmware; a leitura exibida está congelada")
            self.alarm.setVisible(True)
        else:
            self.alarm.setVisible(False)

        # --- indicador de estabilizacao ---
        if self.modo_fw is None:                      # ainda nao chegou telemetria
            self.lbl_stab.setText("estabilização: —")
            self.lbl_stab.setObjectName("stab_off")
        elif self.falha:                              # com falha o criterio nao vale
            self.lbl_stab.setText("estabilização: suspensa (falha)")
            self.lbl_stab.setObjectName("stab_off")
        elif self.estavel is None:                    # firmware antigo, sem a coluna
            self.lbl_stab.setText("estabilização: indisponível (firmware antigo)")
            self.lbl_stab.setObjectName("stab_off")
        elif self.modo_fw != 1:                       # so faz sentido em automatico
            self.lbl_stab.setText("estabilização: só em automático")
            self.lbl_stab.setObjectName("stab_off")
        elif self.estavel:
            self.lbl_stab.setText("● ESTÁVEL  |  dentro da faixa")
            self.lbl_stab.setObjectName("stab_on")
        else:
            self.lbl_stab.setText("estabilizando...")
            self.lbl_stab.setObjectName("stab_off")

        # --- indicador de acomodacao termica (firmware v3.2) ---
        if self.acomodado is None or self.modo_fw is None:
            self.lbl_acom.setVisible(False)
        else:
            self.lbl_acom.setVisible(True)
            if self.falha or self.modo_fw != 1:
                self.lbl_acom.setText("acomodação: —")
                self.lbl_acom.setObjectName("stab_off")
            elif self.acomodado:
                self.lbl_acom.setText("● ACOMODADO  |  comando parado")
                self.lbl_acom.setObjectName("stab_on")
            else:
                self.lbl_acom.setText("acomodando... (comando ainda derivando)")
                self.lbl_acom.setObjectName("stab_off")

        # --- modo reportado pelo firmware ---
        if self.modo_fw is None:
            self._status_hdr(self.lbl_modo, "na", "—")
        else:
            self._status_hdr(self.lbl_modo,
                             "on" if self.modo_fw == 1 else "wait",
                             MODOS.get(self.modo_fw, "?"))
        self.setStyleSheet(QSS)

    def _on_fail(self, msg):
        self._status_hdr(self.lbl_conn, "off", "erro serial")

    def _on_data(self, d):
        if self.rec_file:
            # O t_ms do arquivo é RELATIVO ao início da gravação: a primeira
            # amostra que chega depois do clique define a origem e sai como 0.
            # O relógio do firmware não é tocado — só a coluna gravada muda.
            if self.rec_keys is None:
                self.rec_keys = d.get('_layout') or CSV_LAYOUTS[10]
                self.rec_file.write(",".join(self.rec_keys) + "\n")
            if self.rec_t0 is None:
                self.rec_t0 = d['t_ms']
            linha = dict(d)
            linha['t_ms'] = d['t_ms'] - self.rec_t0
            self.rec_file.write(",".join(
                fmt_csv(k, linha.get(k)) for k in self.rec_keys) + "\n")
        if self.t_ms0 is None:
            self.t_ms0 = d['t_ms']
        rel_s = (d['t_ms'] - self.t_ms0) / 1000.0
        tnow = rel_s / 60.0
        self.tmin.append(tnow)
        self.temp.append(d['temp_K']); self.tref.append(d['Tref_K']); self.setp.append(d['setpoint_K'])
        if len(self.tmin) > 8000:
            # as quatro listas são aparadas JUNTAS: se uma ficasse com tamanho
            # diferente das outras, o set_data levantaria erro de dimensão
            for L in (self.tmin, self.temp, self.tref, self.setp):
                del L[:len(L) - 8000]

        # --- status vindo do firmware v2 (falha / estabilizacao / modo) ---
        if d.get('falha') is not None:
            nova_falha = bool(int(d['falha']))
            if not nova_falha:
                self.falha_cod = ""
            mudou = (nova_falha != self.falha)
            self.falha = nova_falha
        else:
            mudou = False
        if d.get('estavel') is not None:
            nova_est = bool(int(d['estavel']))
            mudou = mudou or (nova_est != self.estavel)
            self.estavel = nova_est
        else:
            self.estavel = None
        if d.get('modo') is not None:
            novo_modo = int(d['modo'])
            mudou = mudou or (novo_modo != self.modo_fw)
            self.modo_fw = novo_modo
        if d.get('acomodado') is not None:
            novo_ac = bool(int(d['acomodado']))
            mudou = mudou or (novo_ac != self.acomodado)
            self.acomodado = novo_ac
        else:
            self.acomodado = None
        if mudou:
            self._update_status_widgets()

        self.lbl_T.setText(f"{d['temp_K']:.2f} K")
        self.lbl_vdac.setText(f"{d['dac'] / 4095.0 * VREF_DAC:.3f} V  (dac {int(d['dac'])})")
        # miliampères com uma casa na tela; o CSV guarda as cinco do firmware —
        # 13 uA na tela seria ruído visual, no arquivo é dado
        self.lbl_I.setText(f"{1000 * d['corrente_A']:.1f} mA")
        self.lbl_P.setText(f"{d['potencia_W']:.3f} W")
        self.lbl_run.setText(time.strftime("%H:%M:%S", time.gmtime(max(0, rel_s))))

        self.ln_temp.set_data(self.tmin, self.temp)
        self.ln_tref.set_data(self.tmin, self.tref)
        self.ln_setp.set_data(self.tmin, self.setp)

        xhi = self.tmin[-1] if self.tmin else 1
        x0, x1 = max(0, xhi - self.xwin), max(self.xwin, xhi)
        self.ax.set_xlim(x0, x1)
        self.ax.relim(); self.ax.autoscale_view(scalex=False, scaley=True)
        self._redesenha()

    def closeEvent(self, e):
        self._disconnect()
        super().closeEvent(e)


if __name__ == "__main__":
    import sys
    from PySide6.QtGui import QIcon

    # Identidade própria no Windows. Sem isto, rodando o .py, a barra de tarefas
    # mostra o ícone do Python e não o nosso: o Windows agrupa a janela sob o
    # python.exe e usa a identidade dele. Tem que vir ANTES de criar o app.
    # A string é arbitrária, só precisa ser única na máquina.
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(
            "fei.controlador.temperatura")

    app = QtWidgets.QApplication(sys.argv)

    # No app e não na janela: assim as caixas de diálogo (aviso de porta, erro
    # de conexão, seletor do Gravar CSV) herdam o ícone também. O caminho_recurso
    # é a mesma função que resolve o logo, e já trata o caso do executável, onde
    # __file__ aponta para a pasta temporária em vez da pasta do .exe.
    ico = caminho_recurso(ICON_FILE)
    if ico:
        app.setWindowIcon(QIcon(ico))

    w = Main(); w.show()
    sys.exit(app.exec())
