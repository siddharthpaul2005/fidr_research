"""Build napc2027_fdir_revised.docx from the LaTeX source with pandoc (pypandoc_binary).
Pandoc does not resolve \\ref, number captions, keep the \\twocolumn[] title block or number
sections, so this script does those steps before and after the conversion."""
import re, pypandoc
from docx import Document
from docx.shared import Pt
from docx.enum.text import WD_ALIGN_PARAGRAPH

src = open('napc2027_fdir_revised.tex', encoding='utf-8').read()

# 1. Number tables and figures in source order and resolve \ref.
num, cnt = {}, {'table': 0, 'figure': 0}
def caption(m):
    env = m.group(1); cnt[env] += 1
    lab = re.search(r'\\label\{([^}]*)\}', m.group(0))
    if lab: num[lab.group(1)] = cnt[env]
    return m.group(0)
for m in re.finditer(r'\\begin\{(table|figure)\*?\}.*?\\end\{\1\*?\}', src, re.S):
    caption(m)
def add_prefix(m):
    env = m.group(1); body = m.group(0)
    lab = re.search(r'\\label\{([^}]*)\}', body).group(1)
    word = 'Table' if env == 'table' else 'Figure'
    return body.replace(r'\caption{', r'\caption{' + f'{word} {num[lab]}. ', 1)
src = re.sub(r'\\begin\{(table|figure)\*?\}.*?\\end\{\1\*?\}', add_prefix, src, flags=re.S)
src = re.sub(r'\\ref\{([^}]*)\}', lambda m: str(num[m.group(1)]), src)

# 2. Replace the \twocolumn[...] title block with plain centred paragraphs.
i = src.index(r'\twocolumn['); j = src.index(r'\noindent\textbf{Keywords}')
title = (r'\begin{center}' '\n'
         r"\textbf{Onboard Autonomous Fault Detection, Isolation, and Recovery for CubeSat-Class Ion Thruster's Health Monitoring}" '\n\n'
         r'Siddharth Paul$^{1,*}$, Hardik Gangrade$^{2,*}$' '\n\n'
         r'$^{1}$Department of Computer Science and Engineering, Chandigarh University, Mohali, Punjab 140413, India' '\n\n'
         r'$^{2}$Department of Aerospace Engineering, Chandigarh University, Mohali, Punjab 140413, India' '\n\n'
         r'$^{*}$Corresponding authors: codesiddharth2005@gmail.com, hardikgangrade2006@gmail.com' '\n'
         r'\end{center}' '\n\n')
src = src[:i] + title + src[j:]
src = re.sub(r'\\newcolumntype\{P\}.*\n', '', src).replace('P{', 'p{')  # pandoc does not know custom column types
src = re.sub(r'\\(begin|end)\{(table|figure)\*\}', r'\\\1{\2}', src)  # pandoc drops table* captions
open('_pandoc_tmp.tex', 'w', encoding='utf-8').write(src)

pypandoc.convert_file('_pandoc_tmp.tex', 'docx', outputfile='napc2027_fdir_revised.docx',
                      extra_args=['--resource-path=.'])

# 3. Post-process: section numbers, title formatting, running header.
d = Document('napc2027_fdir_revised.docx')
h1 = h2 = 0
for p in d.paragraphs:
    if p.style.name == 'Heading 1' and p.text not in ('ACKNOWLEDGEMENTS', 'REFERENCES'):
        h1 += 1; h2 = 0; p.runs[0].text = f'{h1}. ' + p.runs[0].text
    elif p.style.name == 'Heading 2':
        h2 += 1; p.runs[0].text = f'{h1}.{h2} ' + p.runs[0].text
for k, p in enumerate(d.paragraphs[:6]):
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    if k == 0:
        for r in p.runs: r.font.size = Pt(14); r.bold = True
hdr = d.sections[0].header.paragraphs[0]
hdr.text = '6th National Aerospace Propulsion Conference at IIT Hyderabad, India, 04–06 Jan 2027'
hdr.alignment = WD_ALIGN_PARAGRAPH.CENTER
for r in hdr.runs: r.italic = True; r.font.size = Pt(9)
d.save('napc2027_fdir_revised.docx')
print('tables', len(d.tables), 'images', len(d.inline_shapes), 'refs', num)
