"""Validate deliverable workbook contents and native charts."""
import csv,zipfile,openpyxl,shutil
from pathlib import Path
from xml.etree import ElementTree as et
root=Path("reports/Share")
index=list(csv.DictReader(open(root/'inventory.csv',encoding='utf-8-sig')))
print('batch count / runs / ticks',len(index),sum(int(r['筆數']) for r in index),sum(int(r['時間點']) for r in index))
for p in sorted(root.glob('*.xlsx')):
    b=openpyxl.load_workbook(p,read_only=True,data_only=True)
    with zipfile.ZipFile(p) as z:
        assert z.testzip() is None
        charts=[n for n in z.namelist() if n.startswith('xl/charts/chart') and n.endswith('.xml')]
        for c in charts:
            data=z.read(c);et.fromstring(data)
            assert b'#REF!' not in data and b'<c:pt idx=' in data
    print(p.name,len(b.sheetnames),len(charts))
    if 'runs' in p.name:
        for s in b.worksheets[:-1]:
            assert s.max_row-1==sum(int(r['筆數']) for r in index if r['資料來源']==s.title),(s.title,s.max_row)
    else:
        assert len(charts)==16
        assert b['實車驗收']['S3'].value=='待量測'
        rows=list(b['綜合比較'].values)[1:]
        assert len(rows)==20 and sum(r[2] for r in rows)==5820
        print([(r[1],r[3],round(r[8],5) if r[8] else None) for r in rows[:7]])
        assert b['動態通行'].max_row==73
        assert b['行人停留'].max_row==10
    b.close()
print('PASS')
