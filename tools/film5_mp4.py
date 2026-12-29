"""Offline AV1 video muxer. No audio. Requires Pillow 13 with libavif.

Use the AV1 sample stream in a Pillow image sequence. Preserve the codec
description and sample tables. Write a video handler and a finite movie time.
"""
from io import BytesIO
import struct
from PIL import Image


def boxes(data):
    start=0
    while start<len(data):
        size,name=struct.unpack_from(">I4s",data,start)
        assert 8<=size<=len(data)-start
        yield name,data[start+8:start+size]
        start+=size


def box(name,payload):
    return struct.pack(">I4s",len(payload)+8,name)+payload


def patch(data,offset,raw):
    return data[:offset]+raw+data[offset+len(raw):]


def convert(seq,frames,ms):
    root=dict(boxes(seq))
    ftyp=box(b'ftyp',b'iso8\x00\x00\x00\x00isomiso8av01mp42')
    duration=struct.pack(">Q",frames*ms)

    def movie(data,offset):
        payload=b''
        for name,val in boxes(data):
            if name in (b'trak',b'mdia',b'minf',b'stbl'):
                val=movie(val,offset)
            elif name==b'edts':
                continue
            elif name in (b'mvhd',b'mdhd'):
                assert val[0]==1 and struct.unpack_from(">I",val,20)[0]==1000
                val=patch(val,24,duration)
            elif name==b'tkhd':
                assert val[0]==1
                val=patch(patch(val,28,duration),3,b'\x07')
            elif name==b'hdlr':
                assert val[8:12]==b'pict'
                val=patch(val,8,b'vide')
            elif name==b'stco':
                assert struct.unpack_from(">I",val,4)[0]==1
                val=patch(val,8,struct.pack(">I",offset))
            elif name==b'stsz':
                assert struct.unpack_from(">I",val,8)[0]==frames
            payload+=box(name,val)
        return payload
    offset=len(ftyp)+len(movie(root[b'moov'],0))+16
    return ftyp+box(b'moov',movie(root[b'moov'],offset))+box(b'mdat',root[b'mdat'])


def verify(path,seq,count,ms,previews):
    """Inspect movie structure and decode actual media bytes with libavif."""
    video=path.read_bytes()
    root=dict(boxes(video));moov=dict(boxes(root[b'moov']))
    tr=dict(boxes(moov[b'trak']));md=dict(boxes(tr[b'mdia']))
    tables=dict(boxes(dict(boxes(md[b'minf']))[b'stbl']))
    assert md[b'hdlr'][8:12]==b'vide' and tables[b'stsd'][12:16]==b'av01'
    assert struct.unpack_from(">II",tables[b'stts'],8)==(count,ms)
    assert struct.unpack_from(">Q",moov[b'mvhd'],24)[0]==count*ms
    assert struct.unpack_from(">Q",tr[b'tkhd'],28)[0]==count*ms
    assert sum(struct.unpack_from(f">{count}I",tables[b'stsz'],12))==len(root[b'mdat'])
    assert video[struct.unpack_from(">I",tables[b'stco'],8)[0]:]==root[b'mdat']
    assert root[b'mdat']==dict(boxes(seq))[b'mdat']
    reader=Image.open(BytesIO(seq[:-len(root[b'mdat'])]+root[b'mdat']))
    assert reader.size==(1280,720) and reader.n_frames==count
    for i in range(count):
        reader.seek(i); reader.load()
        if i in previews: reader.save(previews[i])
    print(f"{path.name}   AV1   1280 × 720   {1000/ms:g} fps   {count*ms/1000:g} seconds   {count} frames decoded")


def save(path,frames,count,previews,ms=50):
    from PIL import _avif
    encoder=_avif.AvifEncoder((1280,720),"4:2:0",78,10,4,"auto","full",0,0,
                              False,True,b"",b"",1,b"",None)
    for frame in frames:
        encoder.add(frame.tobytes(),ms,frame.size,"RGB",False)
    seq=encoder.finish()
    path.write_bytes(convert(seq,count,ms))
    verify(path,seq,count,ms,previews)
