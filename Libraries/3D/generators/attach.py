import pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
want = {"U10": "IGCM15F60GA", "C36": "C_Film_MKP1848S63050JP4F"}
for f in b.GetFootprints():
    n = want.get(f.GetReference())
    if not n: continue
    f.Models().clear()
    m = pcbnew.FP_3DMODEL(); m.m_Filename = "${KIPRJMOD}/Libraries/3D/%s.step" % n
    f.Models().push_back(m); print("model ->", f.GetReference(), n)
b.Save(sys.argv[2])
