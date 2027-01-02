"""Temporary read-only preview, locked to the existing office laptop and this device."""
import ipaddress,sys,ssl
from pathlib import Path
from flask import Flask,request,send_file,abort
from werkzeug.serving import make_server
app=Flask(__name__,static_folder=None)
base=Path(__file__).resolve().parent
ip,viewer=map(ipaddress.IPv4Address,sys.argv[1:])
assert ip.is_private and viewer.is_private
port=8789
@app.get('/')
@app.get('/<path:name>')
def get(name='index.html'):
  if (request.host!=f'{ip}:{port}' or request.remote_addr not in (str(viewer),str(ip)) or
      request.headers.get('Sec-Fetch-Site')=='cross-site' and name!='index.html' or
      name not in {'index.html','viewer.js','view.mp4','drive.json','replay.html'} |
      {f'{clip}/{f}' for clip in ('night','queue','traffic','rain','turn','cross','walk','rider') for f in ('view.mp4','drive.json','replay.html')}):
    abort(403)
  if name in ('index.html','viewer.js'):
    path=base/name
  else:
    clip,_,filename=name.rpartition('/')
    clip=clip or 'night'
    path=base/(clip+'.html') if filename=='replay.html' else base.parent/clip/filename
  resp=send_file(path,conditional=True,as_attachment=name.endswith('replay.html'))
  resp.headers.update({'Cache-Control':'private, no-store','Referrer-Policy':'no-referrer',
                       'Content-Security-Policy':"default-src 'none'; script-src 'self'; connect-src 'self'; style-src 'unsafe-inline'; media-src 'self'; frame-ancestors 'none'; base-uri 'none'",
                       'Cross-Origin-Resource-Policy':'same-origin','X-Content-Type-Options':'nosniff'})
  return resp
if __name__=='__main__':
  ctx=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  ctx.load_cert_chain('/data/ragepilot-hal/server.pem')
  make_server(str(ip),port,app,threaded=True,ssl_context=ctx).serve_forever()
