"""Run against an exported private drive directory with the Flask test client."""
import runpy
import sys
from pathlib import Path


def check(path):
    mod = runpy.run_path(str(path))
    app = mod['app']
    app.testing = True
    client = app.test_client()
    def get(path,ip=mod['viewer'],host=f"{mod['host']}:{mod['port']}",headers=None):
        return client.get('/'+path, base_url='https://'+host, environ_overrides={'REMOTE_ADDR':ip},headers=headers)
    for name in mod['files']:
        with get(name) as result:
            assert result.status_code == 200, (name,result.status_code)
            assert 'no-store' in result.headers['Cache-Control']
            if name in ('lab/', 'review', 'compare'):
                assert b'href="/"' in result.data
            if name.endswith('replay.html'):
                assert result.headers['Content-Disposition'].startswith('attachment')
        with get(name,headers={'Sec-Fetch-Site':'cross-site'}) as result:
            assert result.status_code == (200 if name in mod['pages'] else 403),name
        if name.endswith('/view.mp4'):
            with get(name,headers={'Range':'bytes=172-431'}) as result:
                assert result.status_code == 206 and len(result.data)==260
    assert b'Drive replay' in get('').data
    assert get('serve.py').status_code == get('../serve.py').status_code == 404
    assert get('',ip='203.0.113.1').status_code == get('',host='example.com').status_code == 403
    assert client.post('/').status_code == 405
    print('PASS',len(mod['files']),'paths, 8 ranged videos, 8 downloads, host, client, method and cross-site checks')

if __name__ == '__main__':
    check(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).with_name('serve.py'))
