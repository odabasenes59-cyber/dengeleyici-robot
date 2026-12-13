"""rapor.md -> Rapor.docx (pandoc + bicim duzeltmeleri).

Kullanim: python3 olustur.py /yol/pandoc          -> kisa rapor (<=15 sayfa, varsayilan)
          python3 olustur.py /yol/pandoc --uzun  -> uzun surum (rapor_uzun.md + kod ekleri)
Kapak YOK (kullanici ekleyecek): belge Icindekiler ile baslar.
"""
import os
import subprocess
import sys

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Pt, RGBColor

KOK = os.path.dirname(os.path.abspath(__file__))
MATLAB = os.path.join(KOK, "..", "..", "matlab")
ARG = [a for a in sys.argv[1:] if not a.startswith("--")]
UZUN = "--uzun" in sys.argv
PANDOC = ARG[0] if ARG else "pandoc"
LISTE = [
    ("parametreler.m", "Physical parameters"),
    ("robot_dinamik.m", "Nonlinear dynamics (Eq. 3.11–3.14)"),
    ("adim2_kontrolcu_tasarim.m", "Pole placement and LQR design"),
    ("takip_tasarim.m", "Tracking design: augmented system, integral gains, feedforward"),
    ("gurultu_parametreleri.m", "Sensor noise model"),
    ("performans_olc.m", "Performance metrics"),
    ("robot_sim_takip.m", "Running the tracking Simulink model"),
]

# 1) markdown + kod ekleri
md = open(os.path.join(KOK, "rapor_uzun.md" if UZUN else "rapor.md"), encoding="utf-8").read()
for i, (ad, aciklama) in enumerate(LISTE if UZUN else [], 1):
    kod = open(os.path.join(MATLAB, ad), encoding="utf-8").read().rstrip()
    md += f"\n## B.{i} `{ad}` — {aciklama} {{.unnumbered}}\n\n```matlab\n{kod}\n```\n"
tam = os.path.join(KOK, "_rapor_tam.md")
open(tam, "w", encoding="utf-8").write(md)

# 2) referans stil belgesi
ref = os.path.join(KOK, "_referans.docx")
subprocess.check_call([PANDOC, "-o", ref, "--print-default-data-file", "reference.docx"])
d = Document(ref)
st = d.styles
LACIVERT = RGBColor(0x1F, 0x3A, 0x5F)
for ad in ("Normal", "Body Text", "First Paragraph", "Compact"):
    if ad in [s.name for s in st]:
        s = st[ad]
        s.font.name = "Calibri"
        s.font.size = Pt(11)
for ad in ("Body Text", "First Paragraph"):
    s = st[ad]
    s.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    s.paragraph_format.space_after = Pt(6)
    s.paragraph_format.line_spacing = 1.15
for ad, boy in (("Heading 1", 16), ("Heading 2", 13), ("Heading 3", 11.5)):
    s = st[ad]
    s.font.name = "Calibri"
    s.font.size = Pt(boy)
    s.font.bold = True
    s.font.color.rgb = LACIVERT
    s.paragraph_format.space_before = Pt(14 if ad == "Heading 1" else 10)
    s.paragraph_format.space_after = Pt(6)
    s.paragraph_format.keep_with_next = True
st["Heading 1"].paragraph_format.page_break_before = UZUN
for ad in ("Image Caption", "Table Caption"):
    s = st[ad]
    s.font.size = Pt(9.5)
    s.font.italic = True
    s.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
for ad in ("Captioned Figure", "Figure"):
    if ad in [s.name for s in st]:
        st[ad].paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
if "Source Code" in [s.name for s in st]:
    st["Source Code"].font.size = Pt(8.5)
d.save(ref)

# 3) pandoc
cikti = os.path.join(KOK, "Rapor_Dengeleyici_Robot_uzun_43s.docx" if UZUN
                     else "Rapor_Dengeleyici_Robot.docx")
subprocess.check_call([PANDOC, tam, "-o", cikti, "--toc", "--toc-depth=2", "-N",
                       "--reference-doc", ref, "--resource-path", KOK,
                       "-M", "toc-title=Table of Contents", "--syntax-highlighting=tango"])

# 4) son duzeltmeler: tablo cerceveleri, baslik satiri, sayfa numarasi
d = Document(cikti)


def kenar(tablo):
    tblPr = tablo._tbl.tblPr
    b = OxmlElement("w:tblBorders")
    for k in ("top", "left", "bottom", "right", "insideH", "insideV"):
        e = OxmlElement(f"w:{k}")
        e.set(qn("w:val"), "single")
        e.set(qn("w:sz"), "4")
        e.set(qn("w:color"), "8C9BB0")
        b.append(e)
    tblPr.append(b)


for t in d.tables:
    kenar(t)
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for j, satir in enumerate(t.rows):
        for h in satir.cells:
            for p in h.paragraphs:
                for r in p.runs:
                    r.font.size = Pt(9)
                    if j == 0:
                        r.font.bold = True
            if j == 0:
                sh = OxmlElement("w:shd")
                sh.set(qn("w:val"), "clear")
                sh.set(qn("w:color"), "auto")
                sh.set(qn("w:fill"), "DCE6F1")
                h._tc.get_or_add_tcPr().append(sh)

# kisa surum: yalniz Icindekiler'den sonra sayfa sonu (ilk Heading 1 = Abstract)
if not UZUN:
    for p in d.paragraphs:
        if p.style.name == "Heading 1":
            p.paragraph_format.page_break_before = True
            break

# sayfa numarasi (alt bilgi, ortada)
for sec in d.sections:
    p = sec.footer.paragraphs[0] if sec.footer.paragraphs else sec.footer.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run()
    for tip, metin in (("begin", None), (None, "PAGE"), ("end", None)):
        if tip:
            e = OxmlElement("w:fldChar")
            e.set(qn("w:fldCharType"), tip)
        else:
            e = OxmlElement("w:instrText")
            e.set(qn("xml:space"), "preserve")
            e.text = metin
        r._r.append(e)
# Word acilista Icindekiler'i guncellesin
ayar = d.settings.element
uf = OxmlElement("w:updateFields")
uf.set(qn("w:val"), "true")
ayar.append(uf)
d.core_properties.title = ("Modelling, Pole-Placement and LQR Tracking Control of a "
                           "Two-Wheeled Self-Balancing Robot under Sensor Noise")
d.save(cikti)
print(cikti)
