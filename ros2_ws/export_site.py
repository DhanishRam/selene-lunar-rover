"""Write a local metre-grid height field and a matching exclusion mask."""
import argparse
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from lunar import terrain

if __name__ == '__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--site',default='Site01')
    cli.add_argument('--tile',type=int,default=13)
    cli.add_argument('--out',type=Path,default=Path('results/v5/ros/Site01-13.csv'))
    args=cli.parse_args()
    if args.out.name == 'Site01-13.csv' and (args.site,args.tile)!=('Site01',13):
        cli.error('Choose --out for alternate sites to keep file names unambiguous')
    m=terrain(args.site,args.tile)
    z=m['z'].copy()
    z[m['missing']]=np.nan
    args.out.parent.mkdir(parents=True,exist_ok=True)
    np.savetxt(args.out,z,delimiter=',')
    np.savetxt(str(args.out)+'.mask',m['blocked'].astype(int),fmt='%d',delimiter=',')
    print(args.out.resolve(),m['site'],m['tile'],m['source'])
