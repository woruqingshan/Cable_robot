from deployment.local.analyze_phase16_power import voltage_summary


def test_nearest_read_only_within_declared_tolerance():
    rows = [[0,"pulse",[i, i*100000000, i*100000000+1000000,
             500,500,500 if i not in (2,7) else 505,500,500,500]] for i in range(10)]
    assert voltage_summary(rows)=={}
    rows.append([210000000,"servo",dict(id=3,sent=.19,voltage=[11655])])
    report=voltage_summary(rows)[3]
    assert report["excursions"]==2 and report["n"]==1
    assert report["within_150ms"]==[dict(sequence=2,pulse=505,voltage_raw=11655,offset_ms=-1)]
