"""Verify historical evidence and paired results without ROS or MATLAB."""
import csv, gzip, hashlib, json, zipfile
from pathlib import Path
from collections import Counter
base = Path(__file__).resolve().parents[1]
root = base/'records/2026-12-18'
dirs = {'原始研究':'baseline','控制延伸':'local','平順控制':'jerk','動態規劃':'dynamic'}
for entry in (root/'SHA256SUMS').read_text().splitlines():
    expected, path = entry.split('  ',1)
    assert hashlib.sha256((base/path).read_bytes()).hexdigest()==expected, path
for path in (base/'reports').glob('*.xlsx'):
    with zipfile.ZipFile(path) as book:
        assert book.testzip() is None, path
counts=Counter()
seen=set()
with (base/'reports/inventory.csv').open(encoding='utf-8-sig') as file:
    for category,stage,n,*_ in list(csv.reader(file))[1:]:
        path=root/dirs[category]/(stage+'.csv.gz')
        assert path not in seen
        seen.add(path)
        with gzip.open(path,'rt',encoding='utf-8-sig',newline='') as f:
            rows=sum(1 for _ in csv.DictReader(f))
        assert rows==int(n),(path,n,rows)
        counts[category]+=rows
assert len(seen)==52 and sum(counts.values())==59244, counts
f=json.loads((base/'amr_v3/jerk_study/results/freeze.json').read_text())
assert [sum(j[2]=='G11J' for j in f['schedule'][s]) for s in ['Confirm','Dynamic']]==[291,123]
print('Verified 52 batches, 59244 historical rows and frozen schedule',dict(counts))
