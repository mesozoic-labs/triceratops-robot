* Simple models for the simulations. Behavior from the datasheets, written by hand. They are not the makers' own models.

.param VREF=2.495           ; TL431B, +-0.5 %
.param DROPH=1.4 DROPL=1.2  ; L293D output drops at 0.6 A, typical. Worst case 1.8 and 1.8 V

.model D1N5819 D(IS=3.2e-7 N=1.05 RS=0.10 CJO=110p TT=5n)
.model D1N4007 D(IS=7e-9 N=1.8 RS=0.034 CJO=20p TT=5u)
.model DBAT85  D(IS=2.1e-7 N=1.02 RS=2.5 CJO=10p)

* One output of an L293D: takes current only in the direction in which the real one can.
.subckt HALF en a y vs vcc
Bon  on1 0 V = (V(en) > 1.9 ? 1 : 0) * (V(vcc) > 4 ? 1 : 0)
Bh   h1 0 V = V(on1) * (V(a) > 1.9 ? 1 : 0)
Rh   h1 h 1k
Ch   h 0 1n
Bl   l1 0 V = V(on1) * (V(a) > 1.9 ? 0 : 1)
Rl   l1 l 1k
Cl   l 0 1n
Vout yi y 0                 ; ammeter
Bsrc vs yi I = V(h) * min(3, max(0, (V(vs,yi) - 0.6*{DROPH}) / (0.67*{DROPH})))
Bsnk yi 0 I = V(l) * min(3, max(0, (V(yi) - 0.6*{DROPL}) / (0.67*{DROPL})))
Dup  yi vs D1N4007
Ddn  0 yi D1N4007
.ends

.subckt L293D en12 a1 y1 g1 g2 y2 a2 vs en34 a3 y3 g3 g4 y4 a4 vcc
X1 en12 a1 y1 vs vcc HALF
X2 en12 a2 y2 vs vcc HALF
X3 en34 a3 y3 vs vcc HALF
X4 en34 a4 y4 vs vcc HALF
Rs vs 0 1.5k                ; the chip's own current
Rc vcc 0 200
Rg1 g1 0 1m
Rg2 g2 0 1m
Rg3 g3 0 1m
Rg4 g4 0 1m
R4 y4 0 1meg
.ends

* Open-collector comparator: pulls its output low while the minus input is higher than the plus input.
.subckt COMP p m o vcc
Bc c1 0 V = (V(m) > V(p) ? 1 : 0) * (V(vcc) > 2 ? 1 : 0)
Rc c1 c 1k
Cc c 0 300p
Bo o 0 I = V(c) * min(0.016, max(0, (V(o) - 0.05) / 60))
.ends

.subckt LM339 o2 o1 vcc m1 p1 m2 p2 m3 p3 m4 p4 gnd o4 o3
X1 p1 m1 o1 vcc COMP
X2 p2 m2 o2 vcc COMP
X3 p3 m3 o3 vcc COMP
X4 p4 m4 o4 vcc COMP
Rg gnd 0 1m
.ends

.subckt TL431 k a
Bk k a I = min(0.1, max(0, (V(k,a) - {VREF}) / 0.3))
Ck k a 2n
.ends

* Coil of K3 with what holds it: pulls in at 80 % of 12 V, must have let go at 10 % (maker: Finder series 55).
.param RK3=140 LK3=0.5
.subckt COILK3 p m
L1 p x {LK3} IC=0
R1 x m {RK3}
.ends
