import re, pathlib

urdf = pathlib.Path(r"H:\dropbear\dropbear_ros\dropbear\dropbear_copy3.urdf").read_text(encoding="utf-8")
links = re.findall(r'<link\s+name="([^"]+)">(.*?)</link>', urdf, flags=re.S)
bad = []
for name, body in links:
    has_inertial  = "<inertial"  in body
    has_collision = "<collision" in body
    if not (has_inertial and has_collision):
        bad.append((name, has_inertial, has_collision))
print("links missing physics:", len(bad))
print("\n".join(f"{n} inertial={i} collision={c}" for n,i,c in bad[:50]))
