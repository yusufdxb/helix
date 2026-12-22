"""Summarises junit XML files from the graph tests: one CSV row per run label and test.

    python3 tests/graph/results_csv.py [--skip=WORD] LABEL=a.xml LABEL=b.xml OTHER=c.xml > out.csv

--skip leaves out tests of the files after it whose name contains WORD; an empty WORD ends that.

Write the XML with `-o junit_family=xunit1`, which keeps the measured times.
"""

import collections
import statistics
import sys
import xml.etree.ElementTree as ET

rows = collections.defaultdict(lambda: [0, 0, 0, collections.defaultdict(list)])
skip_word = ""
for arg in sys.argv[1:]:
    if arg.startswith("--skip="):
        skip_word = arg[7:]
        continue
    label, path = arg.split("=", 1)
    for case in ET.parse(path).iter("testcase"):
        if skip_word and skip_word in case.get("name"):
            continue
        r = rows[label, " ".join(case.get("name").replace("\\n", " ").replace(",", " ").split())]
        if case.find("skipped") is not None:
            r[2] += 1
        elif case.find("failure") is not None or case.find("error") is not None:
            r[1] += 1
        else:
            r[0] += 1
        for p in case.iter("property"):
            r[3][p.get("name")].append(float(p.get("value")))
print("run,test,passed,failed,skipped,measured_s,min,median,max")
for (label, name), (ok, bad, skip, props) in sorted(rows.items()):
    for prop, v in props.items() or {"": []}.items():
        nums = f"{min(v):.3f},{statistics.median(v):.3f},{max(v):.3f}" if v else ",,"
        print(f"{label},{name},{ok},{bad},{skip},{prop},{nums}")
