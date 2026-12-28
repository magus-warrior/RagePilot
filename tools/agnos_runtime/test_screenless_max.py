from types import SimpleNamespace as NS
from threading import Lock
from unittest.mock import patch
from flask import Flask
from openpilot.system.manager.headless import configure

def test_max():
  app = Flask(__name__)
  live = dict(ignition=True, started=True, manager=True, cruise_targets={'max_kph':78})
  phone = NS(paired=lambda _: False, lock=Lock(), fleet=NS(params=NS(get_bool=lambda _:False)))
  configure(app, lambda:False, lambda:live, phone)
  client = app.test_client()
  base = 'https://test.local:8443'
  def post(data, origin=base):
    return client.post('/ragepilot/cruise',base_url=base,headers={'Origin':origin},json=data,environ_overrides={'ragepilot.wifi':True})
  choices={'action':'choices'}
  with patch('openpilot.selfdrive.frogpilot.fleetmanager.cruise.exchange',return_value=dict(ticket='42',current=80.5)) as exchange:
    assert post(choices).status_code==403
    phone.paired=lambda _:True
    assert post(choices,'https://other.test').status_code==403
    assert post({'action':'pair'}).status_code==400
    live['ignition']=False
    assert post(choices).status_code==409
    live['ignition']=True
    exchange.assert_not_called()
    assert post(choices).json['available']
    assert post(dict(ticket='42',unit='mph',speed=50)).json['applied']
    exchange.assert_called_with(42,80.5)

if __name__=='__main__':
  test_max()
  print('Screenless MAX route passed')
