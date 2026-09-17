"""Draw a package-only planning diagram; no PCB coordinates or routes inferred."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent / "hall_ab_next_revision_package.png"
SCALE = 2
im = Image.new("RGB", (1600 * SCALE, 1190 * SCALE), "#f5f7fa")
d = ImageDraw.Draw(im)
FONT = "/System/Library/Fonts/PingFang.ttc"
def font(size):
    return ImageFont.truetype(FONT, size * SCALE)
def text(x, y, s, size=18, fill="#263343", anchor="lt"):
    d.text((x*SCALE,y*SCALE),s,font=font(size),fill=fill,anchor=anchor)
def rect(box, fill, outline=None, width=1, radius=0):
    b=tuple(round(v*SCALE) for v in box)
    if radius:
        d.rounded_rectangle(b,radius*SCALE,fill=fill,outline=outline,width=width*SCALE)
    else:
        d.rectangle(b,fill=fill,outline=outline,width=width*SCALE)

pins = [
"VBAT","PC13","PC14","PC15","PH0","PH1","NRST","PC0","PC1","PC2","PC3","VSSA","VDDA","PA0","PA1","PA2",
"PA3","VSS","VDD","PA4","PA5","PA6","PA7","PC4","PC5","PB0","PB1","PB2","PB10","PB11","VCAP1","VSS",
"PB12","PB13","PB14","PB15","PC6","PC7","PC8","PC9","PA8","PA9","PA10","PA11","PA12","PA13","VCAP2","VDD",
"PA14","PA15","PC10","PC11","PC12","PD2","PB3","PB4","PB5","PB6","PB7","BOOT0","PB8","PB9","VSS","VDD"]
roles = {2:"M1 H-U",3:"M1 H-V",4:"M1 H-W",24:"M0 H-U",33:"M0 H-V",40:"M0 H-W",56:"M0 A",57:"M0 B",58:"M1 A",59:"M1 B"}
free = {16,17,28,54}
analog = {8,9,10,11,12,13,20,21,22,25}
colors = {"h0":"#dd7315","h1":"#8a50bb","ab":"#1969bd","free":"#238153","analog":"#ba8b70","other":"#cbd2dc"}
def pin_color(n):
    if n in (24,33,40): return colors["h0"]
    if n in (2,3,4): return colors["h1"]
    if n in (56,57,58,59): return colors["ab"]
    if n in free: return colors["free"]
    if n in analog: return colors["analog"]
    return colors["other"]
assert len(pins)==64 and pins[55:59]==["PB4","PB5","PB6","PB7"]
assert len(set(roles))==10 and not (set(roles)&free)

text(60,35,"双轴 Hall + AB · 优先候选 B",34)
text(60,88,"STM32F405RGT6 / LQFP64 顶视图 · 引脚位置示意，不是实际 PCB 布线图",20,fill="#546276")
rect((40,138,1560,1090),"#ffffff",radius=18)
left,top,right,bottom=550,385,1050,885
rect((left,top,right,bottom),"#eef2f7",outline="#6c7c91",width=2,radius=14)
d.ellipse((570*SCALE,405*SCALE,588*SCALE,423*SCALE),fill="#41536b")
text(800,550,"STM32F405RGT6",30,anchor="mt")
text(800,607,"TIM3 → M0 AB",24,fill=colors["ab"],anchor="mt")
text(800,651,"TIM4 → M1 AB",24,fill=colors["ab"],anchor="mt")
text(800,708,"TIM1 / TIM8：双轴驱动保留",20,anchor="mt")
text(800,742,"TIM2：制动保留",20,anchor="mt")
text(800,806,"示意不按比例；实际朝向以 PCB 为准",15,fill="#6b7789",anchor="mt")

for n,name in enumerate(pins,1):
    c=pin_color(n)
    label=f"{name}"
    if n in roles: label += "  " + roles[n]
    elif n in free: label += "  预留"
    elif n in (5,6): label += "  HSE"
    elif n in (8,9,10,11): label += "  电流采样"
    if n<=16:
        y=410+(n-1)*30
        rect((520,y-8,550,y+8),c)
        text(560,y,str(n),12,fill="#627086",anchor="lm")
        text(508,y,label,18,fill=c if n in roles or n in free else "#657287",anchor="rm")
    elif n<=32:
        x=575+(n-17)*30
        rect((x-8,885,x+8,915),c)
        text(x,875,str(n),12,fill="#627086",anchor="mb")
        tile=Image.new("RGBA",(170*SCALE,27*SCALE),(0,0,0,0))
        ImageDraw.Draw(tile).text((0,0),label,font=font(16),fill=c if n in roles or n in free else "#657287")
        tile=tile.rotate(90,expand=True)
        im.paste(tile,(int((x-12)*SCALE),int(921*SCALE)),tile)
    elif n<=48:
        y=860-(n-33)*30
        rect((1050,y-8,1080,y+8),c)
        text(1040,y,str(n),12,fill="#627086",anchor="rm")
        text(1092,y,label,18,fill=c if n in roles or n in free else "#657287",anchor="lm")
    else:
        x=1025-(n-49)*30
        rect((x-8,355,x+8,385),c)
        text(x,396,str(n),12,fill="#627086",anchor="mt")
        tile=Image.new("RGBA",(170*SCALE,27*SCALE),(0,0,0,0))
        ImageDraw.Draw(tile).text((0,0),label,font=font(16),fill=c if n in roles or n in free else "#657287")
        tile=tile.rotate(90,expand=True)
        im.paste(tile,(int((x-12)*SCALE),int(178*SCALE)),tile)

text(85,211,"M1 霍尔集中在 2 / 3 / 4 脚",22,fill=colors["h1"])
text(85,250,"三路来自同一 GPIOC 快照",18,fill="#66758a")
text(1100,220,"两组 AB 集中在 56–59 脚",22,fill=colors["ab"])
text(1100,259,"优先保证安静走线与连续回流",18,fill="#66758a")
text(1110,940,"M0 霍尔：24 / 33 / 40 脚",20,fill=colors["h0"])
text(1110,979,"从下部与右侧逻辑区引入",18,fill="#66758a")
text(75,767,"1 脚方向按左上圆点识别",18,fill="#66758a")
text(75,804,"保留 PA2 / PA3 成对扩展",18,fill=colors["free"])
text(75,841,"PB2 / PD2 继续预留",18,fill=colors["free"])

# Lower pin labels are inside the dedicated gutter; footer begins below it.
legend=[("ab","硬件 AB"),("h0","M0 霍尔"),("h1","M1 霍尔"),("free","空闲预留"),("analog","模拟输入 / 参考")]
for i,(key,label) in enumerate(legend):
    x=95+i*280
    rect((x,1100,x+19,1119),colors[key],radius=3)
    text(x+30,1100,label,18)
text(60,1143,"待 PCB 核对：连接器位置、输入调理、板层、地平面、开关节点与 ADC / HSE 邻近关系。",18,fill="#5b687c")
im.resize((1600,1190),Image.Resampling.LANCZOS).save(OUT)
print(OUT)
