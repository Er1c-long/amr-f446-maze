from concurrent.futures import ThreadPoolExecutor
from itertools import permutations
import subprocess,csv,sys
exe,out=sys.argv[1:3]
def run(pair):
 a,b=pair
 p=subprocess.run([exe,*map(str,[a%5,a//5,b%5,b//5])],capture_output=True,text=True)
 return (a%5,a//5,b%5,b//5,p.returncode,p.stdout.strip())
with open(out,'w',newline='') as f, ThreadPoolExecutor(max_workers=5) as pool:
 w=csv.writer(f);w.writerow(['sx','sy','gx','gy','rc','metrics'])
 for row in pool.map(run,permutations(range(25),2)):
  w.writerow(row);f.flush()
