#!/usr/bin/env python3
"""make_report4.py — docs/lab4-report.md -> docs/lab4-report.docx -> docs/lab4-report.pdf.
pandoc (стилі з docs/lab2-report.docx), потім python-docx: титульна сторінка як у ЛР2 (по центру / праворуч),
Times New Roman, розрив сторінки після титулу; PDF — LibreOffice headless.
  python3 tools/make_report4.py
"""
import os
import subprocess

from docx import Document
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK
from docx.oxml.ns import qn
from docx.shared import Pt

D = 'docs'
MD, DOCX = f'{D}/lab4-report.md', f'{D}/lab4-report.docx'

subprocess.run(['pandoc', MD, '-o', DOCX, '--resource-path', D,
                '-f', 'markdown+pipe_tables+implicit_figures', '--toc-depth=2'], check=True)

doc = Document(DOCX)
for st in ('Normal', 'Body Text', 'First Paragraph', 'Compact', 'Heading 1', 'Heading 2', 'Heading 3', 'Heading 4', 'Title', 'Source Code', 'Image Caption'):
    try:
        s = doc.styles[st]
    except KeyError:
        continue
    s.font.name = 'Times New Roman'
    rpr = s.element.get_or_add_rPr()
    rf = rpr.find(qn('w:rFonts'))
    if rf is None:
        rf = rpr.makeelement(qn('w:rFonts'), {})
        rpr.append(rf)
    for a in ('w:ascii', 'w:hAnsi', 'w:cs', 'w:eastAsia'):
        rf.set(qn(a), 'Times New Roman')
# Титул: усе до першого заголовка «Лабораторна робота №4» (### у md)
paras = doc.paragraphs
if paras and paras[0].style.name == 'Title':
    paras[0]._element.getparent().remove(paras[0]._element)     # дубль заголовка з YAML
paras = doc.paragraphs
right = False
TITLE_GAP, AUTHOR_GAP, CITY_GAP = 150, 110, 140   # пт: титул на всю сторінку A4
for p in paras:
    if p.style.name.startswith('Heading'):
        p.runs[0].add_break(WD_BREAK.PAGE) if False else None
        break
    t = p.text.strip()
    if t.startswith('Лабораторна робота'):
        p.paragraph_format.space_before = Pt(TITLE_GAP)       # назва роботи — посередині сторінки
    if t.startswith('Виконав'):
        right = True
        p.paragraph_format.space_before = Pt(AUTHOR_GAP)
    if t.startswith('Київ'):
        right = False
        p.paragraph_format.space_before = Pt(CITY_GAP)        # «Київ — рік» — внизу сторінки
    p.alignment = WD_ALIGN_PARAGRAPH.RIGHT if right else WD_ALIGN_PARAGRAPH.CENTER
    for r in p.runs:
        r.font.size = Pt(14)
    if t.startswith('Київ'):
        p.add_run().add_break(WD_BREAK.PAGE)
# таблиці: сітка колонок, рамки, шрифт 10 пт
from docx.oxml import OxmlElement
TEXTW = 17.0  # см: 21 − 2.5 − 1.5
for tb in doc.tables:
    # pandoc іноді не пише w:gridCol (вузькі pipe-таблиці) — LibreOffice тоді показує 1–2 колонки
    grid = tb._tbl.tblGrid
    ncols = max(len(r.cells) for r in tb.rows)
    if len(grid.findall(qn('w:gridCol'))) != ncols:
        for g in grid.findall(qn('w:gridCol')):
            grid.remove(g)
        for _ in range(ncols):
            g = OxmlElement('w:gridCol'); g.set(qn('w:w'), str(int(TEXTW / ncols * 567))); grid.append(g)
    tblPr = tb._tbl.tblPr
    b = OxmlElement('w:tblBorders')
    for e in ('top', 'left', 'bottom', 'right', 'insideH', 'insideV'):
        x = OxmlElement(f'w:{e}')
        x.set(qn('w:val'), 'single'); x.set(qn('w:sz'), '4'); x.set(qn('w:color'), '808080')
        b.append(x)
    tblPr.append(b)
    for row in tb.rows:
        for c in row.cells:
            for pp in c.paragraphs:
                for r in pp.runs:
                    r.font.size = Pt(10)
for p in doc.paragraphs:
    if p.style.name.startswith('Heading'):
        p.alignment = WD_ALIGN_PARAGRAPH.LEFT
        for r in p.runs:
            r.font.color.rgb = None
# поля сторінки як у ЛР2
from docx.shared import Cm
for sec in doc.sections:
    sec.page_width, sec.page_height = Cm(21), Cm(29.7)
    sec.left_margin, sec.right_margin, sec.top_margin, sec.bottom_margin = Cm(2.5), Cm(1.5), Cm(2), Cm(2)
# зображення — на ширину поля
sec = doc.sections[0]
maxw = sec.page_width - sec.left_margin - sec.right_margin
for shp in doc.inline_shapes:
    if shp.width > maxw:
        k = maxw / shp.width
        shp.width = int(shp.width * k)
        shp.height = int(shp.height * k)
doc.save(DOCX)
subprocess.run(['soffice', '--headless', '--convert-to', 'pdf', '--outdir', D, DOCX], check=True,
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=dict(os.environ, HOME=os.environ.get('HOME', '/tmp')))
print('->', DOCX, f'{D}/lab4-report.pdf')
