from PIL import Image, ImageDraw, ImageFont
W, H = 1800, 1330
im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"; FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
f = lambda s, b=False: ImageFont.truetype(FB if b else F, s)
RED, BLK, BLU, GRN, GRY = "#d62728", "#222222", "#1f5fbf", "#2a8f3a", "#777777"

def box(x, y, w, h, title, sub, fill):
    d.rounded_rectangle([x, y, x+w, y+h], 16, fill=fill, outline=BLK, width=3)
    d.text((x+w/2, y+28), title, font=f(26, True), fill=BLK, anchor="mm")
    for i, line in enumerate(sub): d.text((x+w/2, y+62+i*28), line, font=f(19), fill="#333", anchor="mm")
def pin(x, y, label, side="l"):
    d.ellipse([x-8, y-8, x+8, y+8], fill="#ffd54a", outline=BLK, width=2)
    d.text((x+14 if side == "l" else x-14, y), label, font=f(18, True), fill=BLK, anchor="lm" if side == "l" else "rm")
def wire(pts, col, w=6):
    d.line(pts, fill=col, width=w, joint="curve")

d.text((W/2, 40), "Gate Node: solar power, radar + relay wiring", font=f(40, True), fill=BLK, anchor="mm")
d.text((W/2, 85), "Red = +   Black = −   Blue = signal   Green = gate opener contacts   Purple = radar", font=f(22), fill="#444", anchor="mm")

# Panel
box(40, 160, 300, 230, "SOLAR PANEL", ["Larkland SLP010-12", "10 W, ~21 V open-circuit", "~17-18 V working"], "#e8f0ff")
pin(340, 330, "+", "r"); pin(340, 370, "−", "r")
# Buck
box(470, 160, 320, 230, "LM2596 BUCK", ["35 V max in", "SET OUTPUT TO 5.0 V", "with a meter FIRST"], "#eef7ee")
pin(470, 330, "IN+"); pin(470, 370, "IN−"); pin(790, 330, "OUT+", "r"); pin(790, 370, "OUT−", "r")
# TP4056
box(920, 160, 330, 300, "TP4056-Protect", ["1 A LiPo charger", "+ over-discharge cutoff", "(USB = bench charging only)"], "#fff4e0")
pin(920, 330, "IN+"); pin(920, 370, "IN−")
pin(1250, 300, "OUT+", "r"); pin(1250, 340, "OUT−", "r"); pin(1250, 400, "B+", "r"); pin(1250, 440, "B−", "r")
# LiPo
box(1400, 520, 330, 180, "LiPo 3.7 V", ["3000 mAh LP103665", "mount in SHADE"], "#ffe9e9")
pin(1400, 650, "+"); pin(1400, 685, "−")
# Heltec
box(1380, 140, 380, 300, "HELTEC LoRa 32 V2", ["gate-node firmware v2", "battery JST (1.25 mm) ←", "antenna vertical, clear of metal"], "#f0e8ff")
pin(1380, 300, "BAT+"); pin(1380, 340, "BAT−")
pin(1760, 290, "3V3", "r"); pin(1760, 330, "GND", "r"); pin(1760, 380, "GPIO23", "r"); pin(1380, 400, "GPIO33")
# Relay
box(1380, 790, 380, 220, "RELAY MODULE", ["SRD-03VDC, jumper on H", "(high = on)"], "#eeeeee")
pin(1760, 870, "VCC", "r"); pin(1760, 910, "GND", "r"); pin(1760, 950, "IN", "r")
pin(1380, 900, "COM"); pin(1380, 950, "NO")
# Gate opener
box(820, 840, 400, 170, "GATE OPENER", ["'push button' / 'open' input", "(dry contact, momentary)"], "#e8ffe8")
pin(1220, 900, "", "r"); pin(1220, 950, "", "r")

# wires: panel -> buck
wire([(340, 330), (470, 330)], RED); wire([(340, 370), (470, 370)], BLK)
# buck -> tp4056
wire([(790, 330), (920, 330)], RED); wire([(790, 370), (920, 370)], BLK)
# tp4056 OUT -> Heltec BAT
wire([(1250, 300), (1380, 300)], RED); wire([(1250, 340), (1380, 340)], BLK)
# tp4056 B -> LiPo
wire([(1250, 400), (1320, 400), (1320, 650), (1400, 650)], RED)
wire([(1250, 440), (1300, 440), (1300, 685), (1400, 685)], BLK)
# heltec -> relay
wire([(1760, 290), (1790, 290), (1790, 870), (1760, 870)], RED, 4)
wire([(1760, 330), (1780, 330), (1780, 910), (1760, 910)], BLK, 4)
wire([(1760, 380), (1770, 380), (1770, 950), (1760, 950)], BLU, 4)
# relay -> gate
wire([(1380, 900), (1220, 900)], GRN); wire([(1380, 950), (1220, 950)], GRN)

notes = ["1. Set the LM2596 to 5.0 V BEFORE connecting the TP4056 (over ~6 V kills it).",
         "2. Check the polarity of the Heltec battery JST lead with a meter: the colours are not standard.",
         "3. Never plug the TP4056 USB in while the panel is connected.",
         "4. The relay closes COM-NO for 0.5 s per 'Open gate' (the pulse length is set in HA)."]
notes.append("5. Radar: component side toward the driveway, away from the antenna and relay; it senses through plastic, NOT metal.")
for i, n in enumerate(notes): d.text((40, 1080+i*40), n, font=f(21), fill=BLK)
PUR = "#7b3fbf"
box(380, 520, 420, 250, "RCWL-0516 RADAR", ["motion: OUT high ~2 s", "~5-7 m range, ~3 mA", "HA: Motion + Motion triggers"], "#f3e8ff")
pin(800, 600, "VIN", "r"); pin(800, 645, "GND", "r"); pin(800, 690, "OUT", "r"); pin(800, 735, "3V3", "r")
wire([(800, 600), (1270, 600), (1270, 300), (1250, 300)], PUR, 4)
wire([(800, 645), (1285, 645), (1285, 340), (1250, 340)], BLK, 4)
wire([(800, 690), (1350, 690), (1350, 400), (1380, 400)], PUR, 4)
d.text((830, 735), "leave unconnected (it is an output)", font=f(18), fill=GRY, anchor="lm")
d.text((900, 580), "VIN → TP4056 OUT+ (battery +)", font=f(17), fill=PUR, anchor="lm")
d.text((900, 712), "OUT → Heltec GPIO33", font=f(17), fill=PUR, anchor="lm")
d.text((40, 1290), "Nothing else connects to the Heltec's USB port at the gate (use it only for flashing / serial).", font=f(20), fill=GRY)
im.save("/w/gate-node-wiring.png")
print("ok")
