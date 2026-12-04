"""从立创EDA(标准版)原理图 JSON 导出 BOM。用法: python3 export_bom.py <原理图.json> <输出.csv>"""
import csv, json, re, sys
from collections import OrderedDict

def natural(s):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', s)]

def parts(path):
    doc = json.load(open(path, encoding='utf-8'))
    for sheet in doc['schematics']:
        for shape in sheet['dataStr']['shape']:
            if not shape.startswith('LIB~'):
                continue
            head = shape.split('#@$', 1)[0].split('~')
            kv = head[3].split('`')
            para = dict(zip(kv[0::2], kv[1::2]))
            texts = {}
            for seg in shape.split('#@$')[1:]:
                f = seg.split('~')
                if f[0] == 'T' and f[1] in ('P', 'N'):
                    texts[f[1]] = f[12] if len(f) > 12 else ''
            ref = texts.get('P', '')
            if not ref or ref.startswith('?') or para.get('package') in (None, 'NONE'):
                continue
            yield ref, texts.get('N', ''), para

def main(src, dst):
    groups = OrderedDict()
    for ref, value, p in parts(src):
        key = (value, p.get('package', ''), p.get('Supplier Part', ''), p.get('Manufacturer Part', ''))
        g = groups.setdefault(key, {'refs': [], 'mfr': p.get('Manufacturer', '')})
        g['refs'].append(ref)
    rows = sorted(groups.items(), key=lambda kv: natural(sorted(kv[1]['refs'], key=natural)[0]))
    with open(dst, 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(['序号', '位号', '数量', '值/型号', '封装', '立创编号', '制造商', '制造商型号'])
        for i, ((value, pkg, lcsc, mpn), g) in enumerate(rows, 1):
            refs = sorted(g['refs'], key=natural)
            w.writerow([i, ','.join(refs), len(refs), value, pkg, lcsc, g['mfr'], mpn])
    print(f'{len(rows)} 行, {sum(len(g["refs"]) for _, g in rows)} 个元件 -> {dst}')

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
