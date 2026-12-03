from copy import deepcopy
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from lxml import etree
import hashlib, json

SOURCE = Path('docs/references/基于环境风险的移动机械臂自适应协同避障研究_初稿.docx')
OUTPUT = Path('docs/references/基于环境风险的移动机械臂自适应协同避障研究_格式对齐版.docx')
W = 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'
NS = {'w': W, 'r': 'http://schemas.openxmlformats.org/officeDocument/2006/relationships', 'm': 'http://schemas.openxmlformats.org/officeDocument/2006/math'}
Q = lambda name: '{%s}%s' % (W, name)


def ensure(parent, tag, before=None):
    node = parent.find(Q(tag))
    if node is not None:
        return node
    node = etree.Element(Q(tag))
    if before is not None and parent.find(Q(before)) is not None:
        parent.insert(parent.index(parent.find(Q(before))), node)
    else:
        parent.append(node)
    return node


def set_attrs(node, **attrs):
    for k, v in attrs.items():
        node.set(Q(k), str(v))


def get_style_id(p):
    ppr = p.find(Q('pPr'))
    ps = ppr.find(Q('pStyle')) if ppr is not None else None
    return ps.get(Q('val')) if ps is not None else ''


def paragraph_text(p):
    chunks=[]
    for el in p.iter():
        if el.tag in (Q('t'), '{%s}t' % NS['m']) and el.text:
            chunks.append(el.text)
        elif el.tag == Q('tab'):
            chunks.append('\t')
        elif el.tag in (Q('br'), Q('cr')):
            chunks.append('\n')
    return ''.join(chunks)


def in_table(p, body):
    node=p.getparent()
    while node is not None and node is not body:
        if node.tag == Q('tbl'):
            return True
        node=node.getparent()
    return False


def set_font_props(rpr, ascii_font='Times New Roman', east_font='宋体', size=24, bold=None):
    rf=ensure(rpr,'rFonts',before='b')
    set_attrs(rf,ascii=ascii_font,hAnsi=ascii_font,eastAsia=east_font,cs=ascii_font)
    sz=ensure(rpr,'sz',before='szCs')
    set_attrs(sz,val=size)
    szcs=ensure(rpr,'szCs')
    set_attrs(szcs,val=size)
    if bold is True:
        b=ensure(rpr,'b',before='bCs')
        b.attrib.pop(Q('val'),None)
        bc=ensure(rpr,'bCs')
        bc.attrib.pop(Q('val'),None)


def set_spacing(ppr, before='0', after='0', line='440', rule='exact'):
    sp=ensure(ppr,'spacing',before='ind')
    set_attrs(sp,before=before,after=after,line=line,lineRule=rule)


def set_section_value(sect, tag, attrs, before_tags=()):
    node=sect.find(Q(tag))
    if node is None:
        node=etree.Element(Q(tag))
        pos=None
        for before in before_tags:
            el=sect.find(Q(before))
            if el is not None:
                pos=sect.index(el)
                break
        if pos is None: sect.append(node)
        else: sect.insert(pos,node)
    set_attrs(node,**attrs)
    return node


def set_page_number(sect, fmt, start):
    return set_section_value(sect,'pgNumType',{'fmt':fmt,'start':start},('cols','formProt','vAlign','titlePg'))


def add_section_type(sect):
    set_section_value(sect,'type',{'val':'nextPage'},('pgSz','pgMar','paperSrc','pgBorders','lnNumType','pgNumType','cols','formProt','vAlign','titlePg'))


def set_title_page(sect, enabled):
    node=sect.find(Q('titlePg'))
    if enabled and node is None:
        node=etree.Element(Q('titlePg'))
        sect.append(node)
    elif not enabled and node is not None:
        sect.remove(node)


def replace_run_size(p, old, new, fonts=None, bold=None):
    for r in p.findall('.//'+Q('r')):
        rpr=r.find(Q('rPr'))
        if rpr is None:
            rpr=etree.Element(Q('rPr'))
            r.insert(0,rpr)
        sz=rpr.find(Q('sz'))
        if sz is None:
            sz=etree.SubElement(rpr,Q('sz'))
        set_attrs(sz,val=new)
        szcs=ensure(rpr,'szCs')
        set_attrs(szcs,val=new)
        if fonts:
            rf=ensure(rpr,'rFonts',before='b')
            set_attrs(rf,**fonts)
        if bold is True:
            b=ensure(rpr,'b',before='bCs'); b.attrib.pop(Q('val'),None)
            bc=ensure(rpr,'bCs'); bc.attrib.pop(Q('val'),None)


def stylize_all_runs(p, size, ascii_font='Times New Roman', east_font='宋体', bold=None):
    for r in p.findall('.//'+Q('r')):
        rpr=r.find(Q('rPr'))
        if rpr is None:
            rpr=etree.Element(Q('rPr')); r.insert(0,rpr)
        set_font_props(rpr,ascii_font,east_font,size,bold)


def serialize(root):
    return etree.tostring(root, xml_declaration=True, encoding='UTF-8', standalone=True)


def text_fingerprint(document_xml):
    root=etree.fromstring(document_xml)
    vals=[]
    for el in root.iter():
        if el.tag in (Q('t'),'{%s}t' % NS['m']) and el.text:
            vals.append(el.text)
    raw='\n'.join(vals).encode('utf-8')
    return hashlib.sha256(raw).hexdigest(),len(raw)

if not SOURCE.exists():
    raise SystemExit(f'Missing source: {SOURCE}')

with ZipFile(SOURCE,'r') as zin:
    files={i.filename: zin.read(i.filename) for i in zin.infolist()}

# Style migration: same A4 page size and body margins as the reference thesis.
styles=etree.fromstring(files['word/styles.xml'])
for style_id,size in [('a',28),('a0',24),('Compact',20),('MergedThesisEquation',24),('1',30),('2',28),('3',28),('TOC1',24),('TOC2',24),('TOC3',24)]:
    style=styles.find("w:style[@w:styleId='%s']"%style_id,NS)
    if style is None:
        continue
    rpr=style.find(Q('rPr'))
    if rpr is None:
        rpr=etree.Element(Q('rPr'))
        style.append(rpr)
    if style_id=='1':
        set_font_props(rpr,'Times New Roman','黑体',30,True)
    elif style_id in ('2','3'):
        set_font_props(rpr,'Times New Roman','黑体',28,True)
    elif style_id in ('TOC1','TOC2','TOC3'):
        set_font_props(rpr,'Times New Roman','宋体',24,None)
    elif style_id=='MergedThesisEquation':
        set_font_props(rpr,'Times New Roman','宋体',24,None)
    elif style_id=='Compact':
        set_font_props(rpr,'Times New Roman','宋体',20,None)
    else:
        set_font_props(rpr,'Times New Roman','宋体',size,None)
    ppr=style.find(Q('pPr'))
    if style_id in ('a','a0','MergedThesisEquation'):
        if ppr is None:
            ppr=etree.Element(Q('pPr')); style.insert(style.index(rpr),ppr)
        set_spacing(ppr,'0','0','440','exact')
    if style_id in ('1','2','3'):
        if ppr is None:
            ppr=etree.Element(Q('pPr')); style.insert(style.index(rpr),ppr)
        jc=ensure(ppr,'jc',before='spacing'); set_attrs(jc,val='center' if style_id=='1' else 'start')
# Make the regular body style explicitly match the reference's 12 pt / 22 pt body text.
body_style=styles.find("w:style[@w:styleId='a0']",NS)
if body_style is not None:
    ppr=body_style.find(Q('pPr'))
    ind=ensure(ppr,'ind',before='jc') if ppr is not None else None
    if ind is not None: set_attrs(ind,firstLine='420')
# Table cells retain their compact size and leading after Body Text changes.
compact=styles.find("w:style[@w:styleId='Compact']",NS)
if compact is not None:
    ppr=compact.find(Q('pPr'))
    if ppr is None:
        ppr=etree.Element(Q('pPr')); compact.insert(compact.index(compact.find(Q('rPr'))),ppr)
    set_spacing(ppr,'0','0','360','auto')
files['word/styles.xml']=serialize(styles)

# Document layout, page-number sections, and direct-format cleanup.
doc=etree.fromstring(files['word/document.xml'])
body=doc.find('.//w:body',NS)
body_sect=body.find(Q('sectPr'))
if body_sect is None: raise SystemExit('No final section properties in source.')
# Existing cover break is the empty page-break paragraph immediately after the date.
cover_break=None
for p in body.findall(Q('p')):
    if any(br.get(Q('type'))=='page' for br in p.iter(Q('br'))):
        cover_break=p; break
if cover_break is None: raise SystemExit('Could not find the title-page break.')
cover_ppr=cover_break.find(Q('pPr'))
if cover_ppr is None:
    cover_ppr=etree.Element(Q('pPr')); cover_break.insert(0,cover_ppr)
cover_sect=deepcopy(body_sect)
add_section_type(cover_sect)
set_title_page(cover_sect,True)
# Front cover uses the reference's cover-page margins; the body already matches its main margins.
pgmar=cover_sect.find(Q('pgMar'))
set_attrs(pgmar,top='1440',right='1797',bottom='1440',left='1797',header='851',footer='992',gutter='0')
set_section_value(cover_sect,'vAlign',{'val':'center'},('titlePg',))
cover_sect.find(Q('footnotePr')) is not None and cover_sect.remove(cover_sect.find(Q('footnotePr')))
set_title_page(cover_sect,True)
cover_ppr.append(cover_sect)
for br in list(cover_break.iter(Q('br'))):
    if br.get(Q('type'))=='page':
        run=br.getparent()
        if run is not None and run.tag==Q('r'):
            run.getparent().remove(run)
        else:
            br.getparent().remove(br)

# A Roman-numbered front-matter section ends after the symbols table, immediately before Chapter 1.
chapter1=None
for child in list(body):
    if child.tag==Q('p') and paragraph_text(child).strip().replace(' ','').startswith('第1章绪论'):
        chapter1=child; break
if chapter1 is None: raise SystemExit('Could not locate the Chapter 1 heading.')
front_sect=deepcopy(body_sect)
add_section_type(front_sect)
set_title_page(front_sect,False)
if front_sect.find(Q('footnotePr')) is not None: front_sect.remove(front_sect.find(Q('footnotePr')))
set_page_number(front_sect,'upperRoman','1')
section_break=etree.Element(Q('p'))
section_ppr=etree.SubElement(section_break,Q('pPr'))
section_ppr.append(front_sect)
body.insert(body.index(chapter1),section_break)
# Main text uses Arabic numbering from page 1, as in the reference thesis.
set_title_page(body_sect,False)
set_page_number(body_sect,'decimal','1')

# Align body, equations, TOC leaders, headings, and title-page lettering without changing prose.
for p in body.iter(Q('p')):
    sid=get_style_id(p)
    text=paragraph_text(p).strip()
    table_para=in_table(p,body)
    ppr=p.find(Q('pPr'))
    if sid in ('a0','FirstParagraph') and not table_para:
        if ppr is None:
            ppr=etree.Element(Q('pPr')); p.insert(0,ppr)
        set_spacing(ppr,'0','0','440','exact')
        if ppr.find(Q('jc')) is None:
            jc=ensure(ppr,'jc'); set_attrs(jc,val='both')
        if ppr.find(Q('ind')) is None:
            ind=ensure(ppr,'ind',before='jc'); set_attrs(ind,firstLine='420')
        for r in p.findall('.//'+Q('r')):
            rpr=r.find(Q('rPr'))
            if rpr is None: continue
            sz=rpr.find(Q('sz'))
            if sz is not None and sz.get(Q('val'))=='21': set_attrs(sz,val='24')
            szcs=rpr.find(Q('szCs'))
            if szcs is not None and szcs.get(Q('val'))=='21': set_attrs(szcs,val='24')
    elif sid=='MergedThesisEquation':
        if ppr is None:
            ppr=etree.Element(Q('pPr')); p.insert(0,ppr)
        set_spacing(ppr,'0','0','440','exact')
        for r in p.findall('.//'+Q('r')):
            rpr=r.find(Q('rPr'))
            if rpr is None: continue
            sz=rpr.find(Q('sz'))
            if sz is not None and sz.get(Q('val'))=='21': set_attrs(sz,val='24')
            szcs=rpr.find(Q('szCs'))
            if szcs is not None and szcs.get(Q('val'))=='21': set_attrs(szcs,val='24')
    elif sid in ('TOC1','TOC2','TOC3'):
        if ppr is None:
            ppr=etree.Element(Q('pPr')); p.insert(0,ppr)
        set_spacing(ppr,'0','0','440','exact')
    elif sid=='1':
        for r in p.findall('.//'+Q('r')):
            rpr=r.find(Q('rPr'))
            if rpr is not None:
                sz=rpr.find(Q('sz'))
                if sz is not None and sz.get(Q('val'))=='32': set_attrs(sz,val='30')
                szcs=rpr.find(Q('szCs'))
                if szcs is not None and szcs.get(Q('val'))=='32': set_attrs(szcs,val='30')
    if text=='目录':
        if ppr is None:
            ppr=etree.Element(Q('pPr')); p.insert(0,ppr)
        jc=ensure(ppr,'jc',before='spacing'); set_attrs(jc,val='center')
        stylize_all_runs(p,30,'Times New Roman','黑体',True)

# Cover title uses the same hierarchy and sizes as the reference title page.
for p in body.findall(Q('p')):
    text=paragraph_text(p).strip()
    if text=='硕士学位论文初稿':
        stylize_all_runs(p,84,'Times New Roman','黑体',True)
    elif text.startswith('基于环境风险的移动机械臂'):
        stylize_all_runs(p,52,'Times New Roman','黑体',True)
    elif text.startswith('Research on Adaptive Cooperative Obstacle Avoidance'):
        stylize_all_runs(p,28,'Times New Roman','宋体',True)
    elif text.startswith(('作者  ','培养单位  ','学科专业与学位类别')):
        stylize_all_runs(p,36,'Times New Roman','宋体',True)
    elif text=='2026年10月':
        stylize_all_runs(p,32,'Times New Roman','宋体',True)

files['word/document.xml']=serialize(doc)

# Match the reference's thin rule below the running header.
header_path='word/header1.xml'
if header_path in files:
    header=etree.fromstring(files[header_path])
    p=header.find('.//w:p',NS)
    if p is not None:
        ppr=p.find(Q('pPr'))
        if ppr is None:
            ppr=etree.Element(Q('pPr')); p.insert(0,ppr)
        pb=ensure(ppr,'pBdr',before='tabs')
        bottom=pb.find(Q('bottom'))
        if bottom is None: bottom=etree.SubElement(pb,Q('bottom'))
        set_attrs(bottom,val='single',sz='4',space='1',color='000000')
    files[header_path]=serialize(header)

# Ask Word/LibreOffice to refresh PAGE/PAGEREF/TOC field results on open/export.
settings_path='word/settings.xml'
if settings_path in files:
    settings=etree.fromstring(files[settings_path])
    update=settings.find(Q('updateFields'))
    if update is None:
        update=etree.Element(Q('updateFields')); settings.append(update)
    set_attrs(update,val='true')
    files[settings_path]=serialize(settings)

with ZipFile(OUTPUT,'w',ZIP_DEFLATED,compresslevel=6) as zout:
    for name,data in files.items():
        zout.writestr(name,data)

with ZipFile(SOURCE) as zs, ZipFile(OUTPUT) as zo:
    before=text_fingerprint(zs.read('word/document.xml'))
    after=text_fingerprint(zo.read('word/document.xml'))
    report={
        'source':str(SOURCE),'output':str(OUTPUT),'source_bytes':SOURCE.stat().st_size,'output_bytes':OUTPUT.stat().st_size,
        'document_text_fingerprint_before':before[0],'document_text_fingerprint_after_first_pass':after[0],
        'document_text_bytes_before':before[1],'document_text_bytes_after_first_pass':after[1],
        'document_text_unchanged_first_pass':before==after,
        'modified_parts':['word/document.xml','word/styles.xml','word/header1.xml','word/settings.xml'],
        'layout_changes':['cover page margins and vertical centering','Roman front-matter pagination','Arabic body pagination restarted at 1','12 pt body text with 22 pt exact leading','12 pt table-of-contents text with 22 pt exact leading','15 pt chapter headings','running-header bottom rule']
    }
Path('drafts/thesis_format_alignment_20261129/first_pass_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False,indent=2))
