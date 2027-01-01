#!/usr/bin/env python3
"""Decode V6A only. Raw counters, no assumption about the sleep timebase."""
import argparse, json, struct
from pathlib import Path
HEADER = struct.Struct("<IIIIQQ")
RECORD = struct.Struct("<IIQQQ")
MAGIC, VERSION, SIZE, NREC = 0x41365052, 1, 816, 3
AP = "READ_OK TOC_MAP_FAILED INVALID_TOC NO_GLOBAL_PARTITION PART_MAP_FAILED INVALID_PARTITION BAD_DIRECTORY ITEM_631_ABSENT UNEXPECTED_ITEM_SIZE UNSTABLE".split()
RS = "READ_OK MAP_FAILED UNSUPPORTED_ID UNSUPPORTED_CONFIG".split()

def parse(data):
    if len(data)!=SIZE or HEADER.unpack_from(data)[:4]!=(MAGIC,VERSION,SIZE,NREC):
        raise ValueError("invalid V6A snapshot")
    system, interrupt = HEADER.unpack_from(data)[4:]
    ap, length, rs, rid, solver, cfg, valid, changed = struct.unpack_from("<8I",data,160)
    if ap>=len(AP) or rs>=len(RS) or valid&changed or (valid|changed)>127:
        raise ValueError("invalid metadata")
    if not ap and not 32<=length<=128:
        raise ValueError("bad APSS length")
    slots = cfg>>27
    nt=(cfg>>12)&63
    if not rs and (not 1<=slots<=16 or not 7<=nt<=32 or (rid>>16)&255 not in (3,4)):
        raise ValueError("bad RSC configuration")
    rec=[]
    for i in range(4):
        if i==3 and ap:
            rec.append(dict(source="APSS-631",error=AP[ap]))
            continue
        tag, count, entered, exited, accum = RECORD.unpack_from(data,32+32*i)
        raw=tag.to_bytes(4,'little').rstrip(b'\0')
        rec.append(dict(source="APSS-631" if i==3 else "RPMh",tag=raw.decode('ascii','replace'),
            tag_hex=f"{tag:08x}",tag_printable=bool(raw.strip()) and all(32<=c<=126 for c in raw),
            count=count,last_entered_raw=entered,last_exited_raw=exited,accumulated_raw=accum))
    banks=[]
    for i in range(7 if not rs else 0):
        s,m,s2,m2=struct.unpack_from('<4I',data,192+i*16)
        ok=bool(valid&(1<<i))
        if ok and (s!=s2 or m!=m2 or m>>slots or s==0xffffffff):
            raise ValueError('bad TCS validity')
        commands={}
        if i>=3 and ok:
            for j in range(slots):
                if m&(1<<j):
                    addr,val=struct.unpack_from('<II',data,304+(i-3)*128+8*j)
                    commands[j]={'address':hex(addr),'data':hex(val)}
        banks.append(dict(index=i,role=('active' if i<3 else 'sleep' if i<5 else 'wake'),
            valid=ok,changed=bool(changed&(1<<i)),status=[s,s2],enable=[m,m2],commands=commands))
    return dict(system_time_100ns=system,interrupt_time_100ns=interrupt,records=rec,
                apss=AP[ap],item_bytes=length,rsc=RS[rs],rsc_id=hex(rid) if rs!=1 else None,
                hw_solver=(solver>>24)&1 if not rs else None,banks=banks)

def compare(before,after):
    interval=after["interrupt_time_100ns"]-before["interrupt_time_100ns"]
    result=[]
    for i,(a,b) in enumerate(zip(before['records'],after['records'])):
        ok=(interval>0 and (i!=3 or before["item_bytes"]==after["item_bytes"]) and a.get('tag_printable') and b.get('tag_printable')
            and a['tag_hex']==b['tag_hex'] and a['count']<=b['count']
            and a['accumulated_raw']<=b['accumulated_raw'])
        result.append(dict(index=i,source=a['source'],tag=a.get('tag'),
            count_delta=b['count']-a['count'] if ok else None,
            accumulated_ticks_delta=b['accumulated_raw']-a['accumulated_raw'] if ok else None))
    return dict(before=before,after=after,interval_100ns=interval,deltas=result,
                note="Sample interval includes awake time. Banks are awake snapshots only.")

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('before',type=Path)
    p.add_argument('after',type=Path,nargs='?')
    args=p.parse_args()
    raw=parse(args.before.read_bytes())
    print(json.dumps(compare(raw,parse(args.after.read_bytes())) if args.after else raw,indent=2))
