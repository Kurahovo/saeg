L=[]
L.append("G21");L.append("G90")
L.append("G0 X250 Y250");L.append("G0 Z5")
L.append("G3 X250 Y250 I-20 J0 Z-6 F300")   # винтовое врезание
L.append("F3000")
y=10;d=1
while y<=490:
    L.append(f"G1 X{490 if d>0 else 10} Y{y}")
    ny=y+8
    if ny<=490: L.append(f"G3 X{490 if d>0 else 10} Y{ny} I0 J4")
    y=ny;d*=-1
L.append("G0 Z5")
for cx in range(60,480,60):
    for cy in range(60,460,60):
        L.append(f"G0 X{cx+5} Y{cy}");L.append("G1 Z-6 F300")
        L.append(f"G3 X{cx+5} Y{cy} I-5 J0");L.append("G0 Z5")
L.append("G0 Z5");L.append("M30")
open("stress.nc","w").write("\n".join(L)+"\n")
print("lines:",len(L))
