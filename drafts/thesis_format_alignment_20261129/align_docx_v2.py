from copy import deepcopy
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from lxml import etree
import hashlib, json

SOURCE=Path('docs/references/基于环境风险的移动机械臂自适应协同避障研究_初稿.docx')
OUTPUT=Path('docs/references/基于环境风险的移动机械臂自适应协同避障研究_格式对齐版.docx')
W='http://schemas.openxmlformats.org/wordprocessingml/2006/main'
M='http://schemas.openxmlformats.org/officeDocument/2006/math'
NS={'w':W,'r':'http://schemas.openxmlformats.org/officeDocument/2006/relationships'}
Q=lambda name:'{%s}%s'%(W,name)


def ensure(parent,tag,before=None):
    el=parent.find(Q(tag))
    if el is not None:return el
    el=etree.Element(Q(tag))
    ref=parent.find(Q(before)) if before else None
    parent.insert(parent.index(ref),el) if ref is not None else parent.append(el)
    return el

def set_attrs(el,**attrs):
    for k,v in attrs.items():el.set(Q(k),str(v))

def style_id(p):
    pp=p.find(Q('pPr')); st=pp.find(Q('pStyle')) if pp is not None else None
    return st.get(Q('val')) if st is not None else ''

def text_of(p):
    out=[]
    for el in p.iter():
        if el.tag in (Q('t'),'{%s}t'%M) and el.text:out.append(el.text)
        elif el.tag==Q('tab'):out.append('\t')
        elif el.tag in (Q('br'),Q('cr')):out.append('\n')
    return ''.join(out)

def normalized(s):return ''.join(ch for ch in s if not ch.isspace())

def in_table(p,body):
    e=p.getparent()
    while e is not None and e is not body:
        if e.tag==Q('tbl'):return True
        e=e.getparent()
    return False

def set_font(rpr,ascii_font='Times New Roman',east_font='宋体',size=28,bold=None):
    rf=ensure(rpr,'rFonts',before='b');set_attrs(rf,ascii=ascii_font,hAnsi=ascii_font,eastAsia=east_font,cs=ascii_font)
    sz=ensure(rpr,'sz',before='szCs');set_attrs(sz,val=size)
    szcs=ensure(rpr,'szCs');set_attrs(szcs,val=size)
    if bold is True:
        b=ensure(rpr,'b',before='bCs');b.attrib.pop(Q('val'),None)
        bc=ensure(rpr,'bCs');bc.attrib.pop(Q('val'),None)

def set_style_spacing(ppr,before='0',after='0',line='440',rule='exact'):
    sp=ensure(ppr,'spacing',before='ind');set_attrs(sp,before=before,after=after,line=line,lineRule=rule)

def ensure_style(styles,sid):
    return styles.find("w:style[@w:styleId='%s']"%sid,NS)

def set_section_child(sect,tag,attrs,before_tags=()):
    node=sect.find(Q(tag))
    if node is None:
        node=etree.Element(Q(tag));idx=None
        for name in before_tags:
            ref=sect.find(Q(name))
            if ref is not None:idx=sect.index(ref);break
        sect.insert(idx,node) if idx is not None else sect.append(node)
    set_attrs(node,**attrs);return node

def add_next_page(sect):
    set_section_child(sect,'type',{'val':'nextPage'},('pgSz','pgMar','paperSrc','pgBorders','lnNumType','pgNumType','cols','formProt','vAlign','titlePg'))

def set_title_page(sect,on):
    node=sect.find(Q('titlePg'))
    if on and node is None:sect.append(etree.Element(Q('titlePg')))
    if not on and node is not None:sect.remove(node)

def set_page_number(sect,fmt,start):
    set_section_child(sect,'pgNumType',{'fmt':fmt,'start':start},('cols','formProt','vAlign','titlePg'))

def add_spacing(p,before,after,line,rule):
    pp=p.find(Q('pPr'))
    if pp is None:pp=etree.Element(Q('pPr'));p.insert(0,pp)
    set_style_spacing(pp,before,after,line,rule)
    return pp

def set_runs_size(p,size,fonts=None,bold=None,skip_vertical=False,only_existing=False):
    for r in p.findall('.//'+Q('r')):
        rpr=r.find(Q('rPr'))
        if rpr is None:
            if only_existing:continue
            rpr=etree.Element(Q('rPr'));r.insert(0,rpr)
        if skip_vertical and rpr.find(Q('vertAlign')) is not None:continue
        sz=rpr.find(Q('sz'))
        if only_existing and sz is None:continue
        if sz is None:sz=ensure(rpr,'sz',before='szCs')
        set_attrs(sz,val=size);set_attrs(ensure(rpr,'szCs'),val=size)
        if fonts:
            rf=ensure(rpr,'rFonts',before='b');set_attrs(rf,**fonts)
        if bold is True:
            b=ensure(rpr,'b',before='bCs');b.attrib.pop(Q('val'),None)
            bc=ensure(rpr,'bCs');bc.attrib.pop(Q('val'),None)

def set_rpr_font_only(p,east='黑体',ascii_font='Times New Roman'):
    for r in p.findall('.//'+Q('r')):
        rp=r.find(Q('rPr'))
        if rp is None:rp=etree.Element(Q('rPr'));r.insert(0,rp)
        rf=ensure(rp,'rFonts',before='b');set_attrs(rf,ascii=ascii_font,hAnsi=ascii_font,eastAsia=east,cs=ascii_font)

def fingerprint(xml):
    root=etree.fromstring(xml); vals=[]
    for e in root.iter():
        if e.tag in (Q('t'),'{%s}t'%M) and e.text:vals.append(e.text)
    b='\n'.join(vals).encode();return hashlib.sha256(b).hexdigest(),len(b)

def serialize(root):return etree.tostring(root,xml_declaration=True,encoding='UTF-8',standalone=True)

with ZipFile(SOURCE) as zin: files={i.filename:zin.read(i.filename) for i in zin.infolist()}

# Reference body: 14 pt Song/TNR, 22 pt exact leading; page size and main margins already match.
styles=etree.fromstring(files['word/styles.xml'])
normal=ensure_style(styles,'a')
bodytext=ensure_style(styles,'a0')
for s in (normal,bodytext):
    rp=s.find(Q('rPr'))
    if rp is None:rp=etree.Element(Q('rPr'));s.append(rp)
    set_font(rp,'Times New Roman','宋体',28)
# Normal carries the reference line setting; Body Text inherits it and retains a two-character indent.
np=normal.find(Q('pPr'))
if np is None:np=etree.Element(Q('pPr'));normal.insert(normal.index(normal.find(Q('rPr'))),np)
set_style_spacing(np,'0','0','440','exact')
jc=ensure(np,'jc',before='spacing');set_attrs(jc,val='both')
ind=np.find(Q('ind'))
if ind is not None:np.remove(ind)
bp=bodytext.find(Q('pPr'))
if bp is None:bp=etree.Element(Q('pPr'));bodytext.insert(bodytext.index(bodytext.find(Q('rPr'))),bp)
sp=bp.find(Q('spacing'))
if sp is not None:bp.remove(sp)
ind=ensure(bp,'ind',before='jc');set_attrs(ind,firstLine='560')
# Table cells stay 10 pt and left by default; explicit centered cells keep their own alignment.
compact=ensure_style(styles,'Compact')
if compact is not None:
    rp=compact.find(Q('rPr'))
    if rp is None:rp=etree.Element(Q('rPr'));compact.append(rp)
    set_font(rp,'Times New Roman','宋体',20)
    pp=compact.find(Q('pPr'))
    if pp is None:pp=etree.Element(Q('pPr'));compact.insert(compact.index(rp),pp)
    sp=pp.find(Q('spacing'))
    if sp is not None:pp.remove(sp)
    jc=ensure(pp,'jc',before='spacing');set_attrs(jc,val='start')
# Match chapter title levels and spacing from the reference's Heading 1-3 paragraphs.
for sid,size,align in [('1',30,'center'),('2',28,'start'),('3',28,'start')]:
    s=ensure_style(styles,sid)
    rp=s.find(Q('rPr'))
    if rp is None:rp=etree.Element(Q('rPr'));s.append(rp)
    set_font(rp,'Times New Roman','黑体',size,True)
    pp=s.find(Q('pPr'))
    if pp is None:pp=etree.Element(Q('pPr'));s.insert(s.index(rp),pp)
    set_style_spacing(pp,'312','312','312','auto')
    jc=ensure(pp,'jc',before='spacing');set_attrs(jc,val=align)
# Reference TOC levels inherit Normal text size and line spacing.
for sid in ('TOC1','TOC2','TOC3'):
    s=ensure_style(styles,sid)
    rp=s.find(Q('rPr'))
    if rp is None:rp=etree.Element(Q('rPr'));s.append(rp)
    set_font(rp,'Times New Roman','宋体',28)
# Equations stay visually distinct at 12 pt.
eq=ensure_style(styles,'MergedThesisEquation')
if eq is not None:
    rp=eq.find(Q('rPr'))
    if rp is None:rp=etree.Element(Q('rPr'));eq.append(rp)
    set_font(rp,'Times New Roman','宋体',24)
    pp=eq.find(Q('pPr'))
    if pp is None:pp=etree.Element(Q('pPr'));eq.insert(eq.index(rp),pp)
    set_style_spacing(pp,'0','0','440','exact')
files['word/styles.xml']=serialize(styles)

# Sections: centered cover, Roman-numbered front matter, Arabic body starting at 1.
doc=etree.fromstring(files['word/document.xml']);body=doc.find('.//w:body',NS);bodysect=body.find(Q('sectPr'))
if bodysect is None:raise SystemExit('No section properties in source.')
cover_break=None
for p in body.findall(Q('p')):
    if any(br.get(Q('type'))=='page' for br in p.iter(Q('br'))):cover_break=p;break
if cover_break is None:raise SystemExit('Title-page break not found.')
coverppr=cover_break.find(Q('pPr'))
if coverppr is None:coverppr=etree.Element(Q('pPr'));cover_break.insert(0,coverppr)
coversect=deepcopy(bodysect);add_next_page(coversect);set_title_page(coversect,True)
set_attrs(coversect.find(Q('pgMar')),top='1440',right='1797',bottom='1440',left='1797',header='851',footer='992',gutter='0')
set_section_child(coversect,'vAlign',{'val':'center'},('titlePg',))
if coversect.find(Q('footnotePr')) is not None:coversect.remove(coversect.find(Q('footnotePr')))
coverppr.append(coversect)
for br in list(cover_break.iter(Q('br'))):
    if br.get(Q('type'))=='page':
        run=br.getparent()
        if run is not None and run.tag==Q('r'):run.getparent().remove(run)
        else:br.getparent().remove(br)
# Do not match the identically worded TOC entry: require the real Heading 1 style.
chapter1=None
for child in list(body):
    if child.tag==Q('p') and style_id(child)=='1' and normalized(text_of(child)).startswith('第1章绪论'):
        chapter1=child;break
if chapter1 is None:raise SystemExit('Actual Chapter 1 heading not found.')
frontsect=deepcopy(bodysect);add_next_page(frontsect);set_title_page(frontsect,False)
if frontsect.find(Q('footnotePr')) is not None:frontsect.remove(frontsect.find(Q('footnotePr')))
set_page_number(frontsect,'upperRoman','1')
sectp=etree.Element(Q('p'));sectpr=etree.SubElement(sectp,Q('pPr'));sectpr.append(frontsect)
body.insert(body.index(chapter1),sectp)
set_title_page(bodysect,False);set_page_number(bodysect,'decimal','1')

# Format direct paragraphs according to their role without changing their text.
main_started=False
for p in body.iter(Q('p')):
    sid=style_id(p);txt=text_of(p).strip();norm=normalized(txt);pp=p.find(Q('pPr'))
    if sid=='1' and norm.startswith('第1章绪论'):main_started=True
    table=in_table(p,body)
    if sid in ('TOC1','TOC2','TOC3'):
        if pp is None:pp=etree.Element(Q('pPr'));p.insert(0,pp)
        sp=pp.find(Q('spacing'))
        if sp is not None:
            sp.attrib.pop(Q('line'),None);sp.attrib.pop(Q('lineRule'),None)
            if sp.get(Q('before')) is None:set_attrs(sp,before='0')
            if sp.get(Q('after')) is None:set_attrs(sp,after='0')
        # TOC PAGEREF results and labels use the reference's 14 pt TOC text.
        for r in p.findall('.//'+Q('r')):
            rp=r.find(Q('rPr'))
            if rp is not None:
                sz=rp.find(Q('sz'))
                if sz is not None and sz.get(Q('val')) in ('20','21','24'):set_attrs(sz,val='28')
                szcs=rp.find(Q('szCs'))
                if szcs is not None and szcs.get(Q('val')) in ('20','21','24'):set_attrs(szcs,val='28')
    elif sid in ('a0','FirstParagraph') and not table:
        if pp is None:pp=etree.Element(Q('pPr'));p.insert(0,pp)
        jc=pp.find(Q('jc'))
        centered=jc is not None and jc.get(Q('val'))=='center'
        if main_started:
            # Main prose inherits the 14 pt, exact 22 pt leading from Normal.
            direct_sp=pp.find(Q('spacing'))
            if direct_sp is not None:pp.remove(direct_sp)
            if not centered:
                ind=ensure(pp,'ind',before='jc');set_attrs(ind,firstLine='560')
                if jc is None:
                    jc=ensure(pp,'jc',before='spacing');set_attrs(jc,val='both')
                for r in p.findall('.//'+Q('r')):
                    rp=r.find(Q('rPr'))
                    if rp is None:continue
                    if rp.find(Q('vertAlign')) is not None:continue
                    sz=rp.find(Q('sz'))
                    if sz is not None and sz.get(Q('val')) in ('20','21','24'):set_attrs(sz,val='28')
                    szcs=rp.find(Q('szCs'))
                    if szcs is not None and szcs.get(Q('val')) in ('20','21','24'):set_attrs(szcs,val='28')
        else:
            # Abstract pages use the reference's 12 pt front-matter text and 1.5-line rule.
            if not centered:
                set_style_spacing(pp,'0','0','360','auto')
                ind=ensure(pp,'ind',before='jc');set_attrs(ind,firstLine='480')
                if jc is None:
                    jc=ensure(pp,'jc',before='spacing');set_attrs(jc,val='both')
                set_runs_size(p,24,skip_vertical=True)
    elif sid=='1':
        for r in p.findall('.//'+Q('r')):
            rp=r.find(Q('rPr'))
            if rp is not None:
                sz=rp.find(Q('sz'))
                if sz is not None and sz.get(Q('val'))=='32':set_attrs(sz,val='30')
                szcs=rp.find(Q('szCs'))
                if szcs is not None and szcs.get(Q('val'))=='32':set_attrs(szcs,val='30')
    if norm=='目录':
        if pp is None:pp=etree.Element(Q('pPr'));p.insert(0,pp)
        jc=ensure(pp,'jc',before='spacing');set_attrs(jc,val='center')
        set_runs_size(p,30,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'黑体','cs':'Times New Roman'},bold=True)

# Format only the existing cover text; no cover wording or author fields are added or removed.
for p in body.findall(Q('p')):
    t=text_of(p).strip()
    if t=='硕士学位论文初稿':set_runs_size(p,84,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'黑体','cs':'Times New Roman'},bold=True)
    elif t.startswith('基于环境风险的移动机械臂'):set_runs_size(p,52,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'黑体','cs':'Times New Roman'},bold=True)
    elif t.startswith('Research on Adaptive Cooperative Obstacle Avoidance'):set_runs_size(p,28,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'宋体','cs':'Times New Roman'},bold=True)
    elif t.startswith(('作者  ','培养单位  ','学科专业与学位类别')):set_runs_size(p,36,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'宋体','cs':'Times New Roman'},bold=True)
    elif t=='2026年10月':set_runs_size(p,32,fonts={'ascii':'Times New Roman','hAnsi':'Times New Roman','eastAsia':'宋体','cs':'Times New Roman'},bold=True)

files['word/document.xml']=serialize(doc)

# Add the fine bottom rule used by the reference's running header.
if 'word/header1.xml' in files:
    header=etree.fromstring(files['word/header1.xml']);hp=header.find('.//w:p',NS)
    if hp is not None:
        pp=hp.find(Q('pPr'))
        if pp is None:pp=etree.Element(Q('pPr'));hp.insert(0,pp)
        pb=ensure(pp,'pBdr',before='tabs');bt=pb.find(Q('bottom'))
        if bt is None:bt=etree.SubElement(pb,Q('bottom'))
        set_attrs(bt,val='single',sz='4',space='1',color='000000')
    files['word/header1.xml']=serialize(header)
if 'word/settings.xml' in files:
    settings=etree.fromstring(files['word/settings.xml']);u=settings.find(Q('updateFields'))
    if u is None:u=etree.SubElement(settings,Q('updateFields'))
    set_attrs(u,val='true');files['word/settings.xml']=serialize(settings)

with ZipFile(OUTPUT,'w',ZIP_DEFLATED,compresslevel=6) as zout:
    for name,data in files.items():zout.writestr(name,data)
with ZipFile(SOURCE) as a,ZipFile(OUTPUT) as b:
    before=fingerprint(a.read('word/document.xml'));after=fingerprint(b.read('word/document.xml'))
report={'source':str(SOURCE),'output':str(OUTPUT),'source_bytes':SOURCE.stat().st_size,'output_bytes':OUTPUT.stat().st_size,'text_fingerprint_before':before[0],'text_fingerprint_after_first_pass':after[0],'text_bytes_before':before[1],'text_bytes_after_first_pass':after[1],'text_unchanged_first_pass':before==after,'modified_parts':['word/document.xml','word/styles.xml','word/header1.xml','word/settings.xml'],'format_alignment':['14 pt main prose and 22 pt style-level line spacing','12 pt front matter','14 pt TOC levels and reference spacing','15 pt centered chapter headings with reference spacing','A4 cover/body margins','Roman front matter and Arabic body from 1','header bottom rule']}
Path('drafts/thesis_format_alignment_20261129/first_pass_verification_v2.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False,indent=2))
