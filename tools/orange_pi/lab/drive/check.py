"""Exercise non-embedded navigation with private loopback fixtures on the Pi."""
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from threading import Thread
from playwright.sync_api import sync_playwright
import base64,json,re
files={'/':('text/html',Path('index.html').read_bytes()),'/drive.js':('text/javascript',Path('drive.js').read_bytes())}
for name in ('turn','rain','rider','walk','night','queue','traffic','cross'):
  html=Path('../../lab-v5',name+'.html').read_bytes()
  if name in ('turn','rain','rider','queue'):
    files['/'+name+'.json']=('application/json',Path(name+'.json').read_bytes())
  files['/'+name+'/drive.json']=('application/json',Path('../../lab-v5',name,'drive.json').read_bytes())
  files['/'+name+'/view.mp4']=('video/mp4',base64.b64decode(html.split(b'base64,',1)[1].split(b'"',1)[0]))
for key in ('lab/', 'lab/viewer.js', 'compare', 'review'):
  files['/'+key]=('text/javascript' if key.endswith('.js') else 'text/html',
                  Path('fixture',key.replace('/','-')).read_bytes())
class Handler(BaseHTTPRequestHandler):
  def do_GET(self):
    name=self.path.split('?')[0]
    if name not in files:return self.send_error(404)
    tp,content=files[name]
    if 'Range' in self.headers:
      i,j=self.headers['Range'].split('=')[1].split('-')
      i,j=int(i or 0),int(j or len(content)-1)
      self.send_response(206)
      self.send_header('Content-Range','bytes %s-%s/%s'%(i,j,len(content)))
      content=content[i:j+1]
    else:self.send_response(200)
    self.send_header('Content-Length',len(content))
    self.send_header('Content-Type',tp)
    script = "'unsafe-inline'" if name in ('/compare','/review') else "'self'"
    self.send_header('Content-Security-Policy',f"default-src 'none'; img-src data:; media-src 'self'; connect-src 'self'; script-src {script}; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
    self.end_headers()
    try:self.wfile.write(content)
    except (ConnectionError,BrokenPipeError):pass
with ThreadingHTTPServer(('127.0.0.1',0),Handler) as server, sync_playwright() as p:
  Thread(target=server.serve_forever,daemon=True).start()
  b=p.chromium.launch(executable_path='/usr/bin/chromium',chromium_sandbox=True,args=['--disable-gpu','--disable-background-networking'])
  page=b.new_page(viewport={'width':1400,'height':920})
  errors=[]
  page.on('pageerror',lambda e: (errors.append(str(e)),print(e,flush=True)))
  def until(expr,timeout=10000):
    for _ in range(timeout//100):
      if page.evaluate(expr):return
      page.wait_for_timeout(100)
    raise AssertionError([expr,errors,page.evaluate('[document.title,document.body.innerText.slice(-120)]')])
  base='http://127.0.0.1:'+str(server.server_port)
  js=page.evaluate
  page.goto(base+'/')
  until('ready&&v.readyState>=2&&!v.seeking&&index>38&&!v.paused')
  print('auto',js('[index,clock,v.currentTime,frames.length,clip]'),flush=True)
  page.click('#play')
  for width,height in [(1370,820),(390,844)]:
   page.set_viewport_size({'width':width,'height':height})
   for key,frame,mode in [('rider',240,'inset'),('rider',380,'split'),('rain',638,'inset'),('turn',500,'solo'),('turn',538,'split'),('turn',546,'split'),('turn',594,'inset'),('turn',640,'split'),('turn',700,'split'),('turn',712,'solo'),('queue',90,'inset'),('queue',150,'split'),('queue',210,'split'),('queue',330,'split'),('queue',436,'solo')]:
    if js("clip")!=key:
     page.click(f'button[data-clip="{key}"]')
     until('ready&&!v.seeking&&!v.paused')
    js(f"seek({frame}/20-from,false);setLayout('{mode}')")
    until('!v.seeking&&v.readyState>=2&&v.paused&&frames[index].i==='+str(frame))
    assert js('frames[index].sb?.length>0')
    assert js('review.hidden')==(key!='turn')
    if key=='turn':
      assert js('!$("readings").hidden')==(frame in (546,594,700,712))
      if frame==546:
        assert js('[$("judgment").textContent,$("depth").textContent,$("contact").textContent,prediction.textContent]')==['Ranges differ','35.7 m','22.9 m','Path too short']
      if frame==700:
        assert js('[$("judgment").textContent,$("depth").textContent,$("contact").textContent,prediction.textContent]')==['Ranges agree','17.0 m','16.5 m','Path too short']
      if frame==640:assert js('$("detail").textContent.includes("No current")')

      assert js('!!frames[0].landmarks && !pedal.hidden')
      assert js('!cue.hidden')==(frame in (546,594,700,712))
      assert js('!mark.hidden')==(frame in (546,594,700))
      if not js('mark.hidden'):
        assert js('''() => {const a=mark.getBoundingClientRect(),b=v.getBoundingClientRect();
          return a.left>b.left && a.right<b.right && a.top>b.top && a.bottom<b.bottom}''')
      if frame>=700:
        assert js("pedal.textContent==='Driver braking' && frames[index].a.find(o=>o[0]===28)[9]==='van'")
    else:
      assert js('pedal.hidden && cue.hidden && mark.hidden')
    if key=='queue' and frame==330:
      assert js('frames[index].a.some(o=>o[0]===6 && o[5]===1)')
    page.wait_for_timeout(150)
    assert js('Math.abs(v.currentTime-clock)<.051&&v.videoWidth>0&&document.body.scrollWidth<=innerWidth')
    page.screenshot(path=f'view-{width}-{key}-{frame}.jpg',quality=88)
    print(width,key,frame,mode,'OK',flush=True)
   page.click('#above'); assert js("overhead")
   page.click('#chase'); assert js("!overhead")
   page.click('#replay');until('!v.paused&&index<12')
   page.click('#play')
  for width,height in ((320,690),(768,1024),(820,390),(568,320)):
    page.set_viewport_size({'width':width,'height':height})
    assert js("document.body.scrollWidth<=innerWidth && [...document.querySelectorAll('header button')].every(b=>b.getBoundingClientRect().right<=innerWidth)"),width
  page.set_viewport_size({'width':1024,'height':700})
  checked=0
  for key,examples in [('rider',[152,244]),('rain',[328,686]),('turn',[328,686]),('queue',[90,206])]:
    page.goto(base+'/?pause&clip='+key+'&view=split&frame='+str(examples[0]))
    until('ready&&!v.seeking&&v.readyState>=2&&v.paused')
    assert js('frames[index].i')==examples[0]
    assert js('''() => frames.every(({i},j) =>
      [0,-.000001,.000001].every(delta=>trackPosition(i/20+delta,from,frames.length)===j) &&
      (j===0 || Math.floor(trackPosition(i/20-.0001,from,frames.length))===j-1) &&
      (j===frames.length-1 || Math.abs(trackPosition((i+1)/20,from,frames.length)-j-.5)<1e-8))''')
    checked+=js('frames.length')
    for target in examples:
      js(f'seek({target}/20-from,false)')
      until('ready&&!v.seeking&&v.readyState>=2&&v.paused&&frames[index].i==='+str(target))
      assert js('gl.getError()===gl.NO_ERROR&&!gl.isContextLost()')
      assert abs(js('v.currentTime')-target/20)<.000003
      print('seek',key,target,'video',js('v.currentTime'),'3D',js('frames[index].i'),flush=True)
  page.goto(base+'/?pause&clip=turn&view=split&frame=546')
  until('ready&&!v.seeking&&v.readyState>=2&&v.paused')
  for target,state in [(546,'gas'),(547,'off'),(566,'off'),(567,'brake'),(598,'off'),(646,'gas'),(664,'gas'),(665,'off'),(699,'off'),(700,'brake')]:
    js(f'seek({target}/20-from,false)')
    until('!v.seeking&&v.readyState>=2&&v.paused')
    assert js('pedal.dataset.state')==state, (target,js('pedal.dataset.state'))
  page.click('#why')
  assert js('!explain.hidden && v.paused && $("detail").textContent.includes("13.1 m")')
  page.click('#explain [data-jump="546"]')
  until('explain.hidden&&v.paused&&!v.seeking&&frames[index].i===546')
  page.click('#prediction')
  assert js('!plotPrediction')
  page.click('#prediction')
  assert js('plotPrediction')
  for width,height in ((320,690),(390,844),(568,320),(820,390),(768,1024),(1280,860)):
    page.set_viewport_size({'width':width,'height':height})
    for target in (640,700):
      js(f'seek({target}/20-from,false)')
      until('!v.seeking&&v.paused&&frames[index].i==='+str(target))
      page.wait_for_timeout(100)
      page.screenshot(path=f'view-{width}-panel-{target}.jpg',quality=89)
      assert js('document.body.scrollWidth<=innerWidth&&review.scrollWidth<=review.clientWidth&&$("world").clientHeight>90'),(width,height,target,js('[review.scrollWidth,review.clientWidth,$("world").clientHeight]'))
    page.click('#why')
    assert js('!explain.hidden && v.paused')
    page.keyboard.press('Escape')
    assert js('explain.hidden')
  js('seek(640/20-from,false)')
  until('!v.seeking&&frames[index].i===640')
  page.click('#jumps [data-jump="680"]')
  until('v.paused&&!v.seeking&&frames[index].i===680')
  assert js('$("judgment").textContent==="Ranges agree"')
  page.goto(base+'/?clip=turn&view=split&pose=driver&frame=700&pause')
  until("ready&&v.paused&&v.readyState>=2&&!v.seeking&&frames[index].i===700")
  assert js('driver && !overhead && showSurvey && frames[index].a.filter(a=>a[0]<0).length===8')
  # A point straight ahead under a level calibration lands in the image centre.
  assert js("""() => {
    const P=driverMatrix([0,0,0,1.2]);
    const uv=([x,y,z])=>[0,1].map(k=>(P[k]*x+P[k+4]*y+P[k+8]*z+P[k+12])/x);
    return Math.abs(uv([30,0,1.2])[1])<1e-6&&Math.abs(uv([10,1,1.2])[0]-.1*2648/964)<1e-6
  }""")
  for width,height in ((320,690),(390,844),(568,320),(768,1024),(1370,820)):
    page.set_viewport_size({'width':width,'height':height})
    page.wait_for_timeout(160)
    assert js("""() => {
      const l=$('library').getBoundingClientRect(),a=$('tools').getBoundingClientRect(),
            c=v.getBoundingClientRect(),m=canvas.getBoundingClientRect();
      return a.left>=l.right-1 && Math.abs(c.width-m.width)<2 && Math.abs(c.height-m.height)<2 &&
             gl.getError()===gl.NO_ERROR && document.body.scrollWidth<=innerWidth
    }"""), (width,js("[$('tools').offsetLeft,$('library').offsetWidth,v.clientWidth,canvas.clientWidth,v.clientHeight,canvas.clientHeight]"))
    page.screenshot(path=f'view-{width}-driver-700.jpg',quality=92)
  page.click('#why')
  page.click('#survey')
  assert not js('showSurvey')
  page.click('#survey')
  assert js('showSurvey')
  page.keyboard.press('Escape')
  page.click('#above')
  assert js('overhead&&!driver')
  page.wait_for_timeout(150)
  page.screenshot(path='view-1370-above-700.jpg',quality=92)
  page.click('#chase')
  assert js('!driver&&!overhead')
  print('PASS calibrated view, survey controls and parked row',flush=True)
  print('PASS checks for distance, prediction, jumps and six sizes',flush=True)
  print('PASS 10 gas and brake transitions',flush=True)
  print('PASS',checked,'update boundaries plus half steps',flush=True)
  js('seek(until-from-.18,true)')
  until('index<10&&!v.seeking&&!v.paused')
  for path in ('/lab/', '/review', '/compare'):
    page.click('#library summary')
    page.click(f'#library a[href^="{path}"]')
    page.wait_for_url(base+path+'*',wait_until='domcontentloaded')
    if path=='/lab/':
      until('data&&v.readyState>=2&&!v.seeking&&v.videoWidth>0&&clip==="walk"&&index===485')
      assert js("document.querySelectorAll('#clips a').length===8")
      for other in ('rider','night','queue','traffic','rain','turn','cross'):
        page.click(f'#clips a[data-clip="{other}"]')
        page.wait_for_url(base+'/lab/?clip='+other+'&view=split',wait_until='domcontentloaded')
        until('data&&v.readyState>=2&&!v.seeking&&v.videoWidth>0&&clip==="'+other+'"')
      print('PASS 8 recording tabs',flush=True)
    elif path=='/compare':
      until("document.querySelector('#photo').naturalWidth>0")
    else:
      until("document.querySelector('#title').textContent.length>0")
    page.click('a[href="/"]')
    page.wait_for_url(base+'/',wait_until='domcontentloaded')
    until('ready&&v.readyState>=2&&!v.seeking&&!v.paused')
    print('PASS return from',path,flush=True)
  assert not errors,errors
  print('PASS',flush=True)
  b.close()
  server.shutdown()
