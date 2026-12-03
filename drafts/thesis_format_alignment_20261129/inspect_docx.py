import sys, zipfile, json, hashlib
from collections import Counter
from xml.etree import ElementTree as ET
NS={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main','a':'http://schemas.openxmlformats.org/drawingml/2006/main','m':'http://schemas.openxmlformats.org/officeDocument/2006/math'}
W='{%s}'%NS['w']; A='{%s}'%NS['a']; M='{%s}'%NS['m']
def val(el, name):
    if el is None: return None
    x=el.get(W+name)
    return x

def read(path):
    z=zipfile.ZipFile(path)
    doc=ET.fromstring(z.read('word/document.xml'))
    styles=ET.fromstring(z.read('word/styles.xml'))
    body=doc.find('.//w:body',NS)
    names={}
    style_data=[]
    for s in styles.findall('w:style',NS):
        sid=val(s,'styleId'); name=s.find('w:name',NS)
        names[sid]=val(name,'val') if name is not None else sid
        pp=s.find('w:pPr',NS); rp=s.find('w:rPr',NS)
        spacing=pp.find('w:spacing',NS) if pp is not None else None
        ind=pp.find('w:ind',NS) if pp is not None else None
        jc=pp.find('w:jc',NS) if pp is not None else None
        fonts=rp.find('w:rFonts',NS) if rp is not None else None
        sz=rp.find('w:sz',NS) if rp is not None else None
        style_data.append({'id':sid,'name':names[sid],'type':val(s,'type'),'basedOn':val(s.find('w:basedOn',NS),'val'),'next':val(s.find('w:next',NS),'val'),'outline':val(pp.find('w:outlineLvl',NS),'val') if pp is not None and pp.find('w:outlineLvl',NS) is not None else None,'jc':val(jc,'val'),'spacing':{k:val(spacing,k) for k in ['before','after','line','lineRule']} if spacing is not None else None,'ind':{k:val(ind,k) for k in ['left','right','firstLine','hanging']} if ind is not None else None,'fonts':{k:val(fonts,k) for k in ['ascii','hAnsi','eastAsia','cs']} if fonts is not None else None,'size':val(sz,'val') if sz is not None else None})
    paragraphs=[]; styles_c=Counter(); runfonts=Counter(); runsizes=Counter(); directp=Counter(); nonempty=0
    text_chunks=[]
    for p in body.iter(W+'p'):
        texts=[]
        for e in p.iter():
            if e.tag in (W+'t',M+'t') and e.text: texts.append(e.text)
            elif e.tag==W+'tab': texts.append('\t')
            elif e.tag in (W+'br',W+'cr'): texts.append('\n')
        t=''.join(texts)
        if t: text_chunks.append(t)
        ppr=p.find('w:pPr',NS); ps=ppr.find('w:pStyle',NS) if ppr is not None else None
        sid=val(ps,'val') if ps is not None else '(direct/default)'; styles_c[names.get(sid,sid)]+=1
        if ppr is not None:
            sp=ppr.find('w:spacing',NS); ind=ppr.find('w:ind',NS); jc=ppr.find('w:jc',NS)
            sig=(val(jc,'val'), tuple((k,val(sp,k)) for k in ['before','after','line','lineRule']) if sp is not None else None, tuple((k,val(ind,k)) for k in ['left','right','firstLine','hanging']) if ind is not None else None)
            directp[sig]+=1
        for r in p.findall('w:r',NS):
            rpr=r.find('w:rPr',NS)
            if rpr is None: continue
            f=rpr.find('w:rFonts',NS); sz=rpr.find('w:sz',NS)
            if f is not None: runfonts[tuple(val(f,k) for k in ['ascii','hAnsi','eastAsia','cs'])]+=1
            if sz is not None: runsizes[val(sz,'val')]+=1
        if t and (len(paragraphs)<50 or any(x in t for x in ['目录','摘要','参考文献','第1章','第一章'])):
            paragraphs.append({'style':names.get(sid,sid),'text':t[:240]})
        nonempty+=bool(t)
    sects=[]
    for sp in body.iter(W+'sectPr'):
        pg=sp.find('w:pgSz',NS); mar=sp.find('w:pgMar',NS); cols=sp.find('w:cols',NS)
        sects.append({'page':{k:val(pg,k) for k in ['w','h','orient']} if pg is not None else None,'margins':{k:val(mar,k) for k in ['top','right','bottom','left','header','footer','gutter']} if mar is not None else None,'cols':{k:val(cols,k) for k in ['num','space','sep']} if cols is not None else None,'titlePg':sp.find('w:titlePg',NS) is not None,'headers':[val(x,'id') for x in sp.findall('w:headerReference',NS)],'footers':[val(x,'id') for x in sp.findall('w:footerReference',NS)],'pgNumType':(val(sp.find('w:pgNumType',NS),'fmt'),val(sp.find('w:pgNumType',NS),'start')) if sp.find('w:pgNumType',NS) is not None else None})
    rootstyles=styles.find('w:docDefaults',NS)
    defaults={}
    if rootstyles is not None:
        rpr=rootstyles.find('w:rPrDefault/w:rPr',NS); ppr=rootstyles.find('w:pPrDefault/w:pPr',NS)
        fonts=rpr.find('w:rFonts',NS) if rpr is not None else None; sz=rpr.find('w:sz',NS) if rpr is not None else None
        sp=ppr.find('w:spacing',NS) if ppr is not None else None
        defaults={'fonts':{k:val(fonts,k) for k in ['ascii','hAnsi','eastAsia','cs']} if fonts is not None else None,'size':val(sz,'val') if sz is not None else None,'spacing':{k:val(sp,k) for k in ['before','after','line','lineRule']} if sp is not None else None}
    result={'path':path,'bytes':__import__('os').path.getsize(path),'styles_count':len(style_data),'style_data':style_data,'style_counts':styles_c.most_common(50),'direct_paragraph_formats':[(str(k),v) for k,v in directp.most_common(20)],'direct_run_fonts':[(str(k),v) for k,v in runfonts.most_common(20)],'direct_run_sizes':runsizes.most_common(20),'paragraph_count':sum(1 for _ in body.iter(W+'p')),'nonempty_paragraphs':nonempty,'table_count':sum(1 for _ in body.iter(W+'tbl')),'drawings':sum(1 for _ in body.iter(W+'drawing')),'legacy_picts':sum(1 for _ in body.iter(W+'pict')),'inline_shapes':sum(1 for _ in body.iter(W+'object')),'equations':sum(1 for _ in body.iter(M+'oMath')),'sections':sects,'defaults':defaults,'samples':paragraphs,'text_sha256':hashlib.sha256('\n'.join(text_chunks).encode()).hexdigest(),'text_chars':sum(map(len,text_chunks))}
    return result
for path in sys.argv[1:]:
    r=read(path)
    out=path+'.format.json'
    with open(out,'w',encoding='utf8') as f: json.dump(r,f,ensure_ascii=False,indent=2)
    print(json.dumps({k:r[k] for k in ['path','bytes','styles_count','style_counts','direct_paragraph_formats','direct_run_fonts','direct_run_sizes','paragraph_count','nonempty_paragraphs','table_count','drawings','legacy_picts','inline_shapes','equations','sections','defaults','samples','text_sha256','text_chars']},ensure_ascii=False,indent=2))
