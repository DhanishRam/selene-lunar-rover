"""Render the README preview from the 16 s synthetic contact study."""
from math import degrees, pi, sin
from PIL import Image, ImageDraw
from film5 import BG, DOC, GOLD, INK, LINE, MINT, MUTED, RIG, rover, sample, txt


def frame(t):
    state,_ = sample(RIG,t)
    screen = Image.new('RGB',(1200,520),BG)
    screen.paste(rover(state, .53+.19*sin(2*pi*t/16),427),(0,58))
    draw = ImageDraw.Draw(screen)
    txt(draw,32,37,'SELENE  5.0',24,MINT,'b')
    txt(draw,228,37,'Six-wheel suspension',23,INK,'d')
    txt(draw,1162,37,'SYNTHETIC TERRAIN    /    2× REPLAY',17,MUTED,'m','r')
    draw.line((32,70,1168,70),LINE,width=2)
    draw.line((744,100,744,473),LINE,width=2)
    txt(draw,780,122,'Normal load',28,INK,'d')
    txt(draw,1162,122,'N',21,MUTED,'m','r')
    txt(draw,780,170,'LEFT',17,MINT,'m')
    txt(draw,1162,170,'RIGHT',17,GOLD,'m','r')
    for i,(letter,name) in enumerate(zip('fmr',('Front','Middle','Rear'))):
        y = 211+i*43
        txt(draw,971,y,name,18,INK,'d','m')
        for side,sign,color in [('l',-1,MINT),('r',1,GOLD)]:
            load = state['normal_'+side+letter]
            x=971+sign*47
            draw.line((x,y,x+sign*94,y),LINE,width=11)
            draw.line((x,y,x+sign*load*6,y),color,width=11)
            txt(draw,971+sign*170,y,f'{load:.1f}',18,INK,'m','m')
    draw.line((780,333,1163,333),LINE,width=2)
    for i,(k,v) in enumerate([('Body roll',f"{degrees(state['roll']):+.1f}°"),
            ('Support margin',f"{state['margin']*1000:.0f} mm"),('Elapsed time',f'{t:04.1f} s')]):
        txt(draw,780,368+i*42,k,21,MUTED,'n')
        txt(draw,1163,368+i*42,v,21,INK,'m','r')
    draw.line((0,516,1200,516),LINE,width=6)
    draw.line((0,516,1200*t/16,516),MINT,width=6)
    return screen.resize((960,416),Image.Resampling.LANCZOS)


if __name__ == '__main__':
    assert RIG['t'][-1] == 16
    palette = frame(7.2).quantize(colors=128)
    frames = [frame(i/5).quantize(palette=palette,dither=Image.Dither.NONE) for i in range(81)]
    path=DOC/'suspension.gif'
    frames[0].save(path,save_all=True,append_images=frames[1:],duration=[100]*80+[600],
                   loop=0,optimize=True,disposal=1)
    with Image.open(path) as result:
        assert result.n_frames==len(frames)
        print(result.n_frames,path.stat().st_size)
