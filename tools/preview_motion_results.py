#!/usr/bin/env python3
"""Generate a SIMULATED Brain RESULTS picture from the production C++ formatter.

No USB access, robot commands, or measured outcomes. Font rendering is illustrative.
"""
from pathlib import Path
import argparse
import subprocess
import tempfile
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--page",type=int,choices=(1,2),default=1)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="8275k-preview-") as folder:
        exe=Path(folder)/"rows"
        subprocess.run(["clang++","-std=c++20","-I",str(ROOT/"include"),
                        str(ROOT/"tests/motion_results_view_tests.cpp"),"-o",str(exe)],check=True)
        lines=subprocess.check_output([str(exe),"--preview"],text=True).splitlines()
    number_x,motion_x,target_x,status_x,row_y,row_height=map(int,lines[0].split("|"))
    screen=Image.new("RGB",(480,240),"#000000");draw=ImageDraw.Draw(screen)
    font=ImageFont.truetype("/System/Library/Fonts/Menlo.ttc",12)
    def label(x,y,text,color="#ffffff"):
        draw.text((x,y),text,font=font,fill=color,anchor="lt")
    tabs=["SELECT","CHECK","MOTORS","COMPARE","LIFT","RESULTS","DIST"]
    for i,name in enumerate(tabs):
        x=i*68;draw.rectangle((x,0,x+67,29),fill="#1a1a1a" if i==5 else "#000000",outline="#808080")
        label(x+(68-len(name)*8)//2,9,name,"#ffffff" if i==5 else "#808080")
    label(6,36,"Elims Opener | run 1")
    for x,text in ((number_x,"#"),(motion_x,"Motion"),(target_x,"Target / locked side"),(status_x,"Status")):
        label(x,50,text,"#808080")
    tones=["#808080","#2c6fd0","#30d158","#ffd60a","#ff453a"]
    total_pages=(len(lines)-1+7)//8
    start=1+(args.page-1)*8
    for offset,line in enumerate(lines[start:start+8]):
        number,motion,target,status,tone=line.split("|");y=row_y+offset*row_height;color=tones[int(tone)]
        draw.rectangle((3,y-1,477,y+row_height-2),fill="#1a1a1a")
        for x,text in ((number_x,f"{int(number):02d}"),(motion_x,motion),(target_x,target),(status_x,status)):
            label(x,y,text,color)
    # Synthetic partial reset, not a measured robot result. X applied, Y rejected.
    draw.line((3,175,477,175),fill="#808080")
    label(6,177,"RESET 2/6")
    label(110,177,"X only B:N/A","#ffd60a")
    label(6,194,"XY=(58.80,-12.30) d=(-0.70,+0.00) in")
    for x1,x2,text in ((374,421,"<"),(429,477,">")):
        draw.rectangle((x1,177,x2,191),fill="#1a1a1a",outline="#808080")
        label(x1+((x2-x1)-8)//2,178,text)
    label(6,218,"GOOD = configured exit","#808080")
    for x1,x2,text,color in ((280,345,"PREV","#ffffff" if args.page>1 else "#808080"),
                           (408,477,"NEXT","#ffffff" if args.page<total_pages else "#808080")):
        draw.rectangle((x1,209,x2,239),fill="#1a1a1a",outline="#808080")
        label(x1+((x2-x1)-len(text)*8)//2,218,text,color)
    label(355,218,f"{args.page}/{total_pages}")
    picture=Image.new("RGB",(960,530),"#151515")
    picture.paste(screen.resize((960,480),Image.Resampling.NEAREST),(0,0))
    caption=ImageDraw.Draw(picture)
    caption.text((16,494),"SIMULATED FORMAT EXAMPLE - NOT ROBOT TEST RESULTS",
                 font=ImageFont.truetype("/System/Library/Fonts/Menlo.ttc",18),fill="#ffffff")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    picture.save(args.output)
    print(args.output)

if __name__=="__main__":main()
