"""Rebuild report figures from archived study data. Requires Pillow."""
from pathlib import Path
from csv import DictReader
from shutil import copyfile
from PIL import Image, ImageDraw, ImageFont

root = Path(__file__).resolve().parent
src = root.parent / 'docs/c231a/results'
out = root / 'figures'
out.mkdir(exist_ok=True)
copyfile(src/'exp6_trajectories.png', out/'exp6_trajectories.png')
ink, blue, teal, amber = '#172d43', '#285da1', '#00766d', '#a44a19'

def data(name):
    with (src / (name+'.csv')).open() as f:
        return list(DictReader(f))

def font(size):
    for name in ('C:/Windows/Fonts/arial.ttf', 'Arial.ttf', 'DejaVuSans.ttf', 'LiberationSans-Regular.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    raise RuntimeError('Install Arial, DejaVu Sans or Liberation Sans')

def label(x, y, text, color=ink, anchor='lm', size=32):
    draw.text((x,y), str(text), font=font(size), fill=color, anchor=anchor)

im = Image.new('RGB',(2000,422),'white')
draw = ImageDraw.Draw(im)
rows = data('exp1_terminal')
for j, n in enumerate(['3','5','10','20']):
    x = 322 + 420*j
    label(x+160,34,'N = '+n,anchor='mm',size=36)
    for i,(law,title,color) in enumerate([('none','Free endpoint',amber),('cost','Cost only',blue),('set','Cost and set',teal)]):
        y = 114+110*i
        if not j:
            label(16,y,title,color,size=38)
        r = next(r for r in rows if r['N']==n and r['terminal']==law)
        count = round(441*float(r['converged']))
        draw.rectangle((x,y-19,x+300,y+19),'#e8edf2')
        draw.rectangle((x,y-19,x+round(300*count/180),y+19),color)
        label(x+317,y,count,color,size=37)
im.save(out/'exp1_terminal.png')

im = Image.new('RGB',(2000,330),'white')
draw = ImageDraw.Draw(im)
rows = data('exp3_offset_free')
for i,(law,title,col) in enumerate([('nominal','Nominal error (mm)',blue),('offset_free','Compensated error (nm)',teal)]):
    y=148+112*i
    label(12,y,title,col,size=36)
    for j,r in enumerate(r for r in rows if r['task']=='hold' and r['law']==law):
        x=485+j*305
        if not i:
            label(x+130,36,str(round(float(r['bias'])*1000))+' mrad'+(' + drag' if float(r['c']) else ''),anchor='mm',size=34)
        value=float(r['ss_err_mm'])*(1 if not i else 1e6)
        label(x+130,y-24,f'{value:.2f}' if value>=.01 else '<0.01',col,'mm',36)
        draw.rectangle((x,y+14,x+260,y+40),'#e8edf2')
        draw.rectangle((x,y+14,x+round(value*260/(16 if not i else 1.25)),y+40),col)
im.save(out/'exp3_offset_free.png')

im=Image.new('RGB',(920,404),'white')
draw=ImageDraw.Draw(im)
rows=data('exp4_tube')
label(12,39,'Gain bound',size=34)
for j,d in enumerate([.05,.10,.20]):
    label(320+235*j,39,f'{d:.0%}',anchor='mm',size=36)
for i,(maze,width) in enumerate([('M1',10),('M2',6),('M3',4)]):
    y=132+104*i
    label(14,y,maze,size=40)
    for j,d in enumerate([.05,.10,.20]):
        x=320+235*j
        r=next(r for r in rows if r['maze']==maze and r['law']=='tube_soft' and float(r['delta_max'])==d)
        left=width-float(r['margin_p_mm'])
        assert (left>0)==(r['feasible_design']=='True')
        draw.rectangle((x-112,y-47,x+112,y+47),'#dff2ee' if left>0 else '#f7ebe3')
        label(x,y,f'{left:+.2f}',teal if left>0 else amber,'mm',42)
im.save(out/'exp4_tube.png')

for r in data('exp6_mazes'):
    if r['plant']=='disturbed' and r['feasible_design']=='True':
        assert float(r['success']) == (0 if r['law'] in ('pd','lqr') else 1)
print('Two-sided exact 95% limits for 20/20 and 0/20:', .025**(1/20), 1-.025**(1/20))
