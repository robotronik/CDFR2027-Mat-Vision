#!/usr/bin/env python3
"""Make enlarged diagnostic crops from saved results; never used for scoring."""
import argparse
import json
from pathlib import Path
from PIL import Image, ImageDraw


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('report',type=Path);p.add_argument('--dataset',type=Path,required=True);a=p.parse_args()
    rows=[json.loads(line) for line in (a.report/'results.jsonl').read_text().splitlines()]
    lookup={(r['scene'],r['file'],r['method']):r for r in rows}
    cases=[('014-stack3-top_left_edge','face_1'),('020-stack3-top_right_edge','face_1'),('018-block-top_right_edge','face_1'),('008-block-far_center','face_1')]
    output=a.report/'examples';output.mkdir(exist_ok=True)
    for scene,face in cases:
        files=sorted({r['file'] for r in rows if r['scene']==scene})
        panels=[]
        for file in files:
            targets={m:lookup[(scene,file,m)]['targets'][face] for m in ('A_current','C_edge_linear')}
            seed=targets['C_edge_linear'].get('seed_corners_px')
            if not seed:continue
            xs,ys=zip(*seed);left=int(min(xs))-12;top=int(min(ys))-12;right=int(max(xs))+13;bottom=int(max(ys))+13
            original=Image.open(a.dataset/scene/file).convert('RGB').crop((left,top,right,bottom))
            scale=6
            crop=original.resize((original.width*scale,original.height*scale),Image.Resampling.NEAREST)
            panel=Image.new('RGB',(max(crop.width,440),crop.height+80),'#202020');panel.paste(crop,(0,80));d=ImageDraw.Draw(panel)
            d.text((5,5),f'{file}: green=current; cyan=linear; orange=seed',fill='white')
            def xy(point):return ((point[0]-left)*scale,(point[1]-top)*scale+80)
            for name,color in [('seed_corners_px','orange')]:
                pts=[xy(v) for v in targets['C_edge_linear'][name]];d.line(pts+[pts[0]],fill=color,width=1)
            for method,color in [('A_current','#40ff50'),('C_edge_linear','#00ffff')]:
                t=targets[method]
                if 'corners_px' in t:
                    pts=[xy(v) for v in t['corners_px']];d.line(pts+[pts[0]],fill=color,width=2)
                z=t.get('block_center',{});z=z.get('z') if z else None
                text=f'{method}: centre Z={z:.1f} mm' if z is not None else f'{method}: {t.get("error")}'
                d.text((5,25 if method=='A_current' else 45),text,fill=color)
            for edge in targets['C_edge_linear'].get('edge_fit',{}).get('edges',[]):
                for pt in edge['crossings_raw_px']:
                    x,y=xy(pt);d.ellipse((x-1,y-1,x+1,y+1),fill='#ff55ff')
            panels.append(panel)
        if panels:
            canvas=Image.new('RGB',(sum(p.width for p in panels),max(p.height for p in panels)),'#202020');x=0
            for panel in panels:canvas.paste(panel,(x,0));x+=panel.width
            canvas.save(output/f'{scene}-{face}.png')
    print('Saved diagnostic crops:',output)


if __name__=='__main__':main()
