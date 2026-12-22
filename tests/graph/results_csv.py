"""Turns junit XML files from the graph tests into one CSV.

    python3 tests/graph/results_csv.py LABEL=results.xml [LABEL=results.xml ...] > out.csv
"""

import sys
import xml.etree.ElementTree as ET

print("run,test,outcome,measured")
for arg in sys.argv[1:]:
    label, path = arg.split("=", 1)
    for case in ET.parse(path).iter("testcase"):
        bad = case.find("failure") is not None or case.find("error") is not None
        outcome = "failed" if bad else "skipped" if case.find("skipped") is not None else "passed"
        props = ";".join(f"{p.get('name')}={float(p.get('value')):.3f}" for p in case.iter("property"))
        name = case.get("name").replace(chr(10), " ").replace("\\n", " ").replace(",", " ")
        print(f"{label},{name},{outcome},{props}")
