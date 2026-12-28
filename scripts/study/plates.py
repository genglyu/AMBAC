"""Small figure excerpts for analytical comparison. Source pages are linked in the study."""

import argparse
import shutil
import subprocess
from pathlib import Path

from .render import CACHE, FIG

# PDF id, source page, long side and crop rectangle in the scaled coordinate
# system. Preserve the original aspect ratio and linework.
PLATES={
    "rx78":("623",11,2150,(1600,90,367,603)),
    "zaku":("657",10,2700,(1557,98,481,704)),
    "ball":("531",9,1950,(997,369,563,500)),
    "zeong":("517",2,2700,(1407,195,772,743))
}
OGGO="https://gundam-official.com/media/0079_1_a7c7329cd9/0079_1_a7c7329cd9.png"


def plates(folder):
    folder.mkdir(exist_ok=True,parents=True)
    FIG.mkdir(exist_ok=True,parents=True)
    for key,(doc,number,scale,rect) in PLATES.items():
        item=folder/(doc+'.pdf')
        if not item.exists():
            subprocess.run(["curl","-fLsS","-o",item,"https://manual.bandai-hobby.net/pdf/"+doc+".pdf"],check=True)
        subprocess.run(["pdftoppm","-png","-singlefile","-f",str(number),"-l",str(number),"-scale-to",str(scale),
                        *[str(t) for pair in zip(("-x","-y","-W","-H"),rect,strict=True) for t in pair],item,FIG/(key+"-drawing")], check=True)
    pod=folder/"0079_1_a7c7329cd9.png"
    if not pod.exists():
        subprocess.run(["curl","-fLsS","-o",pod,OGGO],check=True)
    shutil.copyfile(pod,FIG/"oggo-drawing.png")

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--sources",type=Path,default=CACHE/"citations")
    plates(cli.parse_args().sources)
