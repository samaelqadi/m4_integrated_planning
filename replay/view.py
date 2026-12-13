import json,pickle,math
from pathlib import Path
from playwright.sync_api import sync_playwright
D=Path(__file__).resolve().parent
O=Path('screenshots');O.mkdir(exist_ok=True)
scenes=[]
for name in ('multiroom','flight_assisted','maze_bottleneck_dead_end'):
 r,fs,aa,ss=pickle.load((D/'data'/(name+'.pkl')).open('rb'))
 def frame(x):
  ps=[]; idx={}
  def point(p):
   if p[:3] not in idx:
    idx[p[:3]]=len(ps);ps.append([round(i,6) for i in p[:3]])
   return idx[p[:3]]
  edges=[[point(m.source),point(m.target),round(x['weights'][i][0],6),i] for i,(_,_,m) in x['edges'].items() if m.movement!='ROTATE']
  return dict(p=ps,e=edges,n=len(x['states']),a=len(x['edges']),rev=x['rev'],step=x['step'])
 steps=[]
 for j,ids,m,w in aa:
  steps.append([j,m.source[:4],m.movement,round(w,6),[[i,fs[j]['edges'][i][2].target[:4],fs[j]['edges'][i][2].movement,fs[j]['weights'][i][0]] for i in ids]])
 steps.append([len(fs)-1,m.target[:4],r['status'],0,[]])
 scenes.append(dict(f=[frame(x) for x in fs],s=steps,occ=[''.join(map(str,(s[::-1].ravel()+1).tolist())) for s in ss],free=r['free']))
doc=(D/'viewer.html').read_text().replace('SCENES',json.dumps(scenes,separators=(',',':')))
(O/'index.html').write_text(doc)
with sync_playwright() as pw:
 b=pw.chromium.launch(executable_path=__import__('shutil').which('chromium'),args=['--no-sandbox','--disable-dev-shm-usage'])
 page=b.new_page(viewport={'width':1090,'height':890},device_scale_factor=1.5)
 page.set_content(doc)
 for j,(scene,layer,k,name) in enumerate([(0,0,230,'Multiroom'),(1,0,65,'Flight'),(2,0,463,'Maze'),(0,1,194,'Graph'),(0,2,194,'Cost'),(0,3,142,'Planner')]):
  page.evaluate(f'show({scene},{layer},{k})')
  page.screenshot(path=str(O/(str(j+1)+'_'+name+'.png')))
 b.close()
