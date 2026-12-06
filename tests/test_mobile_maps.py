from pathlib import Path
import pytest
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.maps import MapStore


def saver(prefix):
    Path(str(prefix)+'.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    Path(str(prefix)+'.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def test_maps_safe_names_duplicates_and_failure(tmp_path):
    primary=tmp_path/'maps';backup=tmp_path/'backup';backup.mkdir()
    store=MapStore(str(primary),str(backup),saver=saver)
    result=store.save('Phòng mới');assert result['name']=='Phòng mới'
    assert (primary/'Phòng mới.yaml').exists()
    assert 'Phòng mới.pgm' in (primary/'Phòng mới.yaml').read_text(encoding='utf-8')
    with pytest.raises(FileExistsError):store.save('PHÒNG MỚI')
    (backup/'broken.yaml').write_bytes(b'')
    with pytest.raises(FileExistsError):store.save('broken')
    assert any(m['name']=='broken' and not m['available'] for m in store.list_maps())
    for name in ['../bad','a/b','a;echo x','.hidden','', 'x'*65]:
        with pytest.raises(ValueError):store.save(name)
    def fail(prefix):
        Path(str(prefix)+'.pgm').write_bytes(b'partial');raise TimeoutError('timeout')
    broken=MapStore(str(primary),str(backup),saver=fail)
    with pytest.raises(TimeoutError):broken.save('failed')
    assert not (primary/'failed.yaml').exists()
    assert not (primary/'failed.pgm').exists()


def test_two_simultaneous_saves_never_overwrite(tmp_path):
    from concurrent.futures import ThreadPoolExecutor
    store=MapStore(str(tmp_path/'maps'),str(tmp_path/'backup'),saver=saver)
    def attempt():
        try:return store.save('same')['name']
        except FileExistsError:return 'conflict'
    with ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(lambda _:attempt(),range(2)))
    assert sorted(results)==['conflict','same']


def test_map_api_auth_stop_confirmation_and_reset(tmp_path):
    from starlette.testclient import TestClient
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app
    cfg=MobileTeleopConfig(pin='123456',dry_run=True,maps_directory=str(tmp_path/'maps'),maps_backup_directory=str(tmp_path/'backup'))
    with TestClient(create_app(cfg)) as c:
        assert c.get('/api/mobile/maps').status_code==401
        c.post('/api/mobile/login',json={'pin':'123456'})
        assert c.get('/api/mobile/maps').json()=={'maps':[]}
        assert c.post('/api/mobile/maps/reset',json={'confirm':True}).status_code==403
        c.post('/api/mobile/lease')
        assert c.post('/api/mobile/maps/reset',json={'confirm':False}).status_code==422
        assert c.post('/api/mobile/maps',json={'name':'test'}).status_code==409
        c.post('/api/mobile/mode',json={'mode':'mapping'})
        assert c.post('/api/mobile/maps',json={'name':'test'}).status_code==409
        old=c.get('/api/mobile/status').json()['control_epoch']
        r=c.post('/api/mobile/maps/reset',json={'confirm':True});assert r.status_code==200
        s=c.get('/api/mobile/status').json();assert s['stopped'] and s['control_epoch']>old and s['map'] is None
        assert c.post('/api/mobile/maps/reset',json={'confirm':True},headers={'origin':'http://evil.test'}).status_code==403


def test_new_save_does_not_change_existing_files(tmp_path):
    root=tmp_path/'maps';root.mkdir()
    originals={'old.yaml':b'keep yaml','old.pgm':b'keep image','broken.pgm':b''}
    for name,data in originals.items():(root/name).write_bytes(data)
    store=MapStore(str(root),str(tmp_path/'backup'),saver=saver)
    store.save('new')
    assert {name:(root/name).read_bytes() for name in originals}==originals


def test_incomplete_saver_output_is_not_published(tmp_path):
    def empty(prefix):
        Path(str(prefix)+'.pgm').write_bytes(b'')
        Path(str(prefix)+'.yaml').write_text('image: map.pgm')
    store=MapStore(str(tmp_path/'maps'),str(tmp_path/'backup'),saver=empty)
    with pytest.raises(RuntimeError):store.save('empty')
    assert store.list_maps()==[]


def test_yaml_referenced_png_is_available(tmp_path):
    (tmp_path/'floor.yaml').write_text('image: actual.png\n')
    (tmp_path/'actual.png').write_bytes(b'png-data')
    store=MapStore(str(tmp_path),str(tmp_path/'backup'))
    assert next(m for m in store.list_maps() if m['name']=='floor')['available']


def test_map_mutations_wait_for_stop_and_invalidate_old_images():
    source=Path('Tier3_RaspberryPi_Robot/robot/mobile_teleop/static/app.js').read_text(encoding='utf-8')
    for button in ('btnSaveMap','btnConfirmResetMap'):
        handler=source.split(f"getElementById('{button}').addEventListener",1)[1].split('\n  });',1)[0]
        assert 'await executeEmergencyStop()' in handler
        assert handler.index('await executeEmergencyStop()') < handler.index('await mapRequest(')
    assert 'if (generation !== mapImageGeneration) return;' in source


def test_save_map_entry_is_prominent_in_header():
    root=Path('Tier3_RaspberryPi_Robot/robot/mobile_teleop/static')
    html=(root/'index.html').read_text(encoding='utf-8')
    assert 'id="btnOpenMaps"' in html.split('</header>')[0]
    assert 'LƯU MAP' in html.split('</header>')[0]
    assert '#btnOpenMaps' in (root/'styles.css').read_text(encoding='utf-8')


def test_map_panel_has_persistent_exit_and_inherited_font():
    root=Path('Tier3_RaspberryPi_Robot/robot/mobile_teleop/static')
    assert 'btnBackFromMaps' in (root/'index.html').read_text(encoding='utf-8')
    css=(root/'styles.css').read_text(encoding='utf-8')
    assert '.map-manager button, .map-manager input' in css
    assert 'font-family:inherit' in css
