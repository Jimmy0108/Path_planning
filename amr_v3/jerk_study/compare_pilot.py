"""Fresh paired development test of selected downstream modules, before P9. SI,rad."""
from configure import *
def run():
    """Run 15 ideal and 60 noisy settings per candidate plus exact ablations."""
    choice=json.loads((ROOT/'MotionPilot'/'selection.json').read_text())['cfg']
    selected=dict(choice)
    matched=as_rpp(selected)
    groups={'G6':('G6',v3['G6']),'G6plus':('G6',six),'G11plus':('G11',old),
            'G11J':('G11',selected),'G6J':('G6',same_filter(selected,six)),'G8J':('G8',matched)}
    batch('PairedPilot',groups,[('ideal',ROUTES,[6500],[],'base'),('stress',target,list(range(6501,6531)),full,'base')],
        dict(kind='development only, frozen pilot, shared 20 Hz and limits; G8J matched reference and settings'))
if __name__=='__main__':run()
