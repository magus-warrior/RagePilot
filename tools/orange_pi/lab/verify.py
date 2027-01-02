"""Exercise the eight private standalone replays on the Pi in a real browser."""
from pathlib import Path
from playwright.sync_api import sync_playwright

with sync_playwright() as p:
  browser=p.chromium.launch(executable_path='/usr/bin/chromium',chromium_sandbox=True,
                            args=['--disable-gpu','--disable-background-networking'])
  page=browser.new_page(viewport={'width':1360,'height':900})
  errors=[]
  page.on('pageerror',lambda e:errors.append(str(e)))
  js=page.evaluate
  def jump(i):
    js(f'go({i})')
    page.wait_for_function(f'index==={i}&&!v.seeking')

  def check_display():
    return js("""()=>{
      const r=$('world').getBoundingClientRect(),g=document.querySelector('.grid').getBoundingClientRect();
      return document.body.scrollWidth<=innerWidth && Math.abs(W/H-r.width/r.height)<.01 &&
        Math.abs(r.height-g.height)<2 && $('seek').getBoundingClientRect().bottom<=innerHeight+1
    }""")

  for name in ('walk','rider','cross','turn','traffic','night','queue','rain'):
    page.goto(Path(name+'.html').resolve().as_uri())
    page.wait_for_function("v.readyState>=2 && data && index===initial && !v.seeking",timeout=15000)
    start=js('index')
    assert js("boost&&!$('contextBar').hidden&&$('logged').textContent&&$('relation').textContent")
    assert js("document.body.scrollWidth<=innerWidth")
    if name=='walk':
      assert js("$('logged').textContent.includes('Radar') && $('visual').textContent.includes('#67')")
      assert js("$('relation').textContent.includes('2 beyond') && $('relationCue').textContent.includes('Moving')")
      jump(485)
      assert js("hits.filter(o=>o.obj[0]<0&&o.obj[1]===0).length===2")
      page.click('#boost')
      assert js("!boost && hits.every(o=>o.obj[1]!==0) && index===485")
      page.click('#boost')
      assert js("boost && hits.filter(o=>o.obj[1]===0).length===2")
      jump(513)
      assert js("$('relation').textContent.includes('Lost') && hits.every(o=>o.obj[1]!==0)")
      jump(590)
      assert js("$('relation').textContent.includes('left of lane')")
      page.click('#addedLine')
      page.wait_for_function("Math.abs(index-360)<2 && !v.seeking")
      jump(start)
    if name=='rain':
      jump(711)
      assert js("hits.every(o=>o.obj[1]!==0) && $('relation').textContent.includes('Uncertain')")
      jump(start)
    if name=='turn':
      jump(498)
      assert js("$('logged').textContent==='No primary lead' && $('relation').textContent==='Right of path'")
      jump(504)
      assert js("!data.frames[index].study.car")
      jump(start)
    if name=='cross':
      assert js("$('logged').textContent==='Unknown'")
    assert js("v.duration===end && $('download').hidden && stage.dataset.layout==='split'")
    print(name,js("[index,v.duration,$('geo').textContent]"),flush=True)
    page.click('#overlay')
    assert js("getComputedStyle(b.canvas).display==='none'&&v.paused")
    page.click('#overlay')
    assert js("getComputedStyle(b.canvas).display==='block' && index===initial")
    page.click('#inset')
    assert js("getComputedStyle($('camera')).opacity==='1'&&$('camera').clientWidth<$('world').clientWidth")
    page.click('#solo')
    assert js("getComputedStyle($('camera')).opacity==='0' && index===initial")
    page.click('#play')
    page.wait_for_function('index>initial+2')
    page.click('#play')
    assert js('v.paused && index>initial')
    page.click('#angle')
    page.click('#plus')
    assert js('zoom>1 && mode==="angle"')
    page.click('#minus')
    page.click('#top')
    page.click('#labels')
    page.click('#streets')
    page.click('#smooth')
    page.click('#two')
    assert js('!labels&&!streets&&!smooth&&confirmTwo')
    for control in ('raw','smooth','labels','streets','follow','split'):
      page.click('#'+control)
    jump(start)
    if name=='walk':
      assert js("!$('review').hidden && $('counts').textContent.includes('Person × 2')")
      assert js("hits.filter(h=>h.obj[1]===0).length===2")
      assert js("!$('requestKey').hidden && $('plan').textContent.includes('lead0')")
      page.click('[data-go="513"]')
      page.wait_for_function("index===513 && !v.seeking")
      assert js("data.frames[index].plan.standstill && !$('pedals').textContent.includes('down')")
      assert js("hits.every(h=>h.obj[1]!==0)")
      page.click('#acceleration')
      page.wait_for_function("Math.abs(index-360)<2 && !v.seeking")
      page.click('#observations')
      page.wait_for_function("Math.abs(index-360)<2 && !v.seeking")
      jump(590)
      assert js("hits.some(h=>h.obj[0]===208)")
    if name=='rider':
      assert js("$('requestKey').hidden && $('review').hidden===false")
      assert js("hits.filter(h=>[0,1].includes(h.obj[1])).length===1 && data.frames[index].riders[20]===22")
      assert js("$('inspect').textContent.includes('Possible rider')")
      page.click('#smooth')
      assert js("hits.filter(h=>[0,1].includes(h.obj[1])).length===2")
      page.click('#smooth')
      jump(285)
      assert js("$('inspect').textContent.includes('Possible rider') && hits.filter(o=>[0,1].includes(o.obj[1])).length===1")
      page.click('#boost')
      assert js("!$('inspect').textContent.includes('Possible rider')")
      page.click('#boost')
      jump(340)
      assert js("!$('inspect').textContent.includes('Possible rider')")
    if name=='night':
      assert js("$('review').hidden")
      page.click('[data-go="557"]')
      page.wait_for_function("index===557")
      assert js("$('lights').textContent.includes('231 Green') && $('signals').childElementCount>=3")
      assert js('data.frames[557].headings[160][1]==="tail"')
    if name=='cross':
      for frame,ident,angle in [(25,4,-90),(45,8,-90),(335,22,90),(431,26,90)]:
        jump(frame)
        assert js(f"data.frames[index].headings[{ident}][0]==={angle}")
      assert js('!data.frames[434].headings[26]')
      x,y=js("""()=>{
        const h=hits.find(o=>o.obj[0]===26), r=$('world').getBoundingClientRect();
        return [r.left+(h.left+h.right)*.5*r.width/W,r.top+(h.top+h.bottom)*.5*r.height/H]
      }""")
      page.mouse.click(x,y)
      assert js("locked===26 && $('probe').textContent.includes('both box edges moved')")
    if name=='turn':
      assert js("data.frames[index].headings[231][1]==='end'")
      page.click('#solo')
      page.click('#expand')
      page.wait_for_function("stage.classList.contains('expanded')")
      assert check_display()
      page.select_option('#jump','485')
      page.wait_for_function('index===485')
      page.mouse.move(622,400)
      page.mouse.down()
      page.mouse.move(700,466,steps=5)
      page.mouse.up()
      assert js('mode==="angle" && theta>0 && tilt>.625')
      for width,height in ((390,844),(844,390),(1360,900)):
        page.set_viewport_size({'width':width,'height':height})
        page.wait_for_timeout(200)
        assert check_display(), (width,height)
      page.click('#expand')
      page.wait_for_function("!stage.classList.contains('expanded')")
    if name=='queue':
      assert js("!data.frames.some(f=>f.smooth.some(o=>o[0]===14&&o[9]))")
    jump(js('lastIndex'))
    page.click('#prev')
    page.wait_for_function('index===lastIndex-1')
    page.click('#next')
    page.wait_for_function('index===lastIndex')
    assert not errors,errors
  browser.close()
  print('All replays passed')
