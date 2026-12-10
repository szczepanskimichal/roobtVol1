import json, numpy as np, sys
F = json.load(open(f"{sys.argv[1]}/fasteners.json"))
ins = [f for f in F if f["type"] == "insert"]; nuts = [f for f in F if f["type"] == "nut"]
bad = []
for s in [f for f in F if f["type"] == "screw"]:
    p = np.array(s["p"]); n = np.array(s["n"], float); n /= np.linalg.norm(n); tip = p + n * s["L"]
    best = None; bd = 1e9
    for f in ins + nuts:
        if f["link"] != s["link"] or f["d"] != s["d"]: continue
        q = np.array(f["p"]); r = q - p; off = np.linalg.norm(r - np.dot(r, n) * n)
        if off < 0.3 and (best is None or abs(np.dot(r, n)) < bd): best = f; bd = abs(np.dot(r, n))
    if best is None:
        if not s.get("tapped") and not s.get("bench"): bad.append(("NO INSERT/NUT", s["spec"], s["joins"])); 
        continue
    q = np.array(best["p"]); m = np.array(best["n"], float)
    if best["type"] == "insert":
        a = np.dot(tip - q, n)                      # how far the tip goes past the insert mouth
        eng = min(a, best["depth"]); over = a - best["depth"]
        flag = "" if (eng >= (2.5 if s["d"] == 2 else 3.5) and over <= 1.5) else "  <<<"
        if flag: bad.append((s["spec"], s["joins"], f"engaged {eng:.1f} of insert {best['depth']}, past insert end {over:.1f}"))
    else:
        a = np.dot(tip - q, n)
        if a < 0.5: bad.append((s["spec"], s["joins"], f"nut: tip only {a:.1f} past nut face"))
print(len(bad)); [print(b) for b in bad]
