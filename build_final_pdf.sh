#!/usr/bin/env bash
set -euo pipefail
# Run from repository root with report/final_final.md in place.
[ -f report/final_report.md ] || { echo 'Missing report/final_report.md' >&2; exit 1; }
python3 - <<'PY'
import re
from pathlib import Path
p=Path('report/final_report.md')
s=p.read_text(encoding='utf-8')
missing=[]
for target in re.findall(r'!\[[^\]]*\]\(([^)]+)\)',s):
    target=target.split(' "',1)[0]
    if not (p.parent/target).exists():missing.append(target)
if missing:
    print('ERROR: Missing figures:')
    for f in sorted(set(missing)): print(' -',f)
    raise SystemExit(1)
print('Verified all figure paths.')
PY
mkdir -p report/output
pandoc report/final_report.md \
  --from markdown+tex_math_dollars \
  --standalone \
  --pdf-engine=xelatex \
  --resource-path=report:. \
  -V mainfont='Times New Roman' \
  -o report/output/final_report.pdf
printf 'Built: report/output/final_report.pdf\n'
