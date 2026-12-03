from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from lxml import etree
import json

DOCX = Path('docs/references/基于环境风险的移动机械臂自适应协同避障研究_格式对齐版.docx')
PDF_TEXT = Path('drafts/thesis_format_alignment_20261129/formatted_v2_all.txt')
REPORT = Path('drafts/thesis_format_alignment_20261129/toc_page_field_update.json')
W = 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'
NS = {'w': W}
Q = lambda name: '{%s}%s' % (W, name)

def normalize(value):
    return ''.join(ch for ch in value if not ch.isspace())

def roman(value):
    pairs = ((1000, 'M'), (900, 'CM'), (500, 'D'), (400, 'CD'),
             (100, 'C'), (90, 'XC'), (50, 'L'), (40, 'XL'),
             (10, 'X'), (9, 'IX'), (5, 'V'), (4, 'IV'), (1, 'I'))
    out = []
    for number, symbol in pairs:
        count, value = divmod(value, number)
        out.append(symbol * count)
    return ''.join(out)

pages = PDF_TEXT.read_text(encoding='utf-8').split('\f')[:-1]
with ZipFile(DOCX) as src:
    members = {item.filename: src.read(item.filename) for item in src.infolist()}
root = etree.fromstring(members['word/document.xml'])
body = root.find('.//w:body', NS)
bookmarks = {}
for paragraph in body.findall('.//w:p', NS):
    text = ''.join(node.text or '' for node in paragraph.findall('.//w:t', NS))
    for marker in paragraph.findall('.//w:bookmarkStart', NS):
        bookmarks[marker.get(Q('name'))] = text

search_from = 7  # The abstract follows the five-page table of contents.
updated = []
unmatched = []
for paragraph in body.findall('.//w:p', NS):
    style = paragraph.find('w:pPr/w:pStyle', NS)
    if style is None or style.get(Q('val')) not in ('TOC1', 'TOC2', 'TOC3'):
        continue
    for link in paragraph.findall('.//w:hyperlink', NS):
        anchor = link.get(Q('anchor'))
        title = bookmarks.get(anchor, '')
        key = normalize(title)
        if not key:
            continue
        # The first chapter starts the Arabic-numbered body at physical PDF page 11.
        if title.startswith('第1章'):
            search_from = 11
        found = next((index + 1 for index, page in enumerate(pages)
                      if index + 1 >= search_from and key in normalize(page)), None)
        if found is None:
            unmatched.append({'anchor': anchor, 'title': title})
            continue
        search_from = found
        display = roman(found - 1) if found < 11 else str(found - 10)

        children = list(link)
        instr_index = next((i for i, node in enumerate(children)
                            if node.find('.//w:instrText', NS) is not None
                            and 'PAGEREF' in (node.find('.//w:instrText', NS).text or '')), None)
        if instr_index is None:
            unmatched.append({'anchor': anchor, 'title': title, 'reason': 'PAGEREF missing'})
            continue
        result_node = None
        in_result = False
        for node in children[instr_index + 1:]:
            field = node.find('.//w:fldChar', NS)
            if field is not None and field.get(Q('fldCharType')) == 'separate':
                in_result = True
                continue
            if field is not None and field.get(Q('fldCharType')) == 'end':
                break
            if in_result:
                result_node = node.find('.//w:t', NS)
                if result_node is not None:
                    break
        if result_node is None:
            unmatched.append({'anchor': anchor, 'title': title, 'reason': 'PAGEREF result missing'})
            continue
        old = result_node.text or ''
        result_node.text = display
        updated.append({'title': title, 'physical_pdf_page': found,
                        'displayed_page': display, 'old_cached_page': old})

if unmatched:
    raise SystemExit(json.dumps({'unmatched': unmatched}, ensure_ascii=False, indent=2))
members['word/document.xml'] = etree.tostring(
    root, xml_declaration=True, encoding='UTF-8', standalone=True)
with ZipFile(DOCX, 'w', ZIP_DEFLATED, compresslevel=6) as dst:
    for name, data in members.items():
        dst.writestr(name, data)

report = {
    'docx': str(DOCX),
    'rendered_pdf_text': str(PDF_TEXT),
    'page_count': len(pages),
    'toc_pagenumber_fields_updated': len(updated),
    'front_matter_roman_start': updated[:3],
    'body_start': next((item for item in updated if item['title'].startswith('第1章')), None),
    'last_toc_entries': updated[-5:],
    'unmatched': unmatched,
}
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(report, ensure_ascii=False, indent=2))
