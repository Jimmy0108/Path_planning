"""Paired development validation of terminal changes only, 20 Hz. SI, rad."""
from campaign import batch,opt,ROOT,target,ROUTES,full,six
from refine import same_filter,as_rpp
import json
a=json.load(open(ROOT/'MotionPilot/selection.json'))['cfg']
b=json.load(open(ROOT/'Aim/selection.json'))['cfg']
groups={'G11J0':('G11',a),'G11J':('G11',b),'G6J':('G6',same_filter(b,six)),'G8J':('G8',as_rpp(b)),
        'G6plus':('G6',six)}
if __name__=='__main__':
    batch('Precision',groups,[('ideal',ROUTES,[6600],[],'base'),('stress',target,list(range(6601,6631)),full,'base')],
        dict(kind='Pre-search development only. No further tuning on these seeds. Paired policies, G8J and G11J matched reference.'))
