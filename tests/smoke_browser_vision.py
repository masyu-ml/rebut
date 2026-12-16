"""Optional browser smoke test: mocked state and robot acknowledgments, no hardware."""
from pathlib import Path
import json
from playwright.sync_api import sync_playwright
root=Path(__file__).resolve().parents[1];cfg=json.loads((root/'hub/config.json').read_text())
# Fixture telemetry drives the UI without issuing physical robot commands.
state={'connected':True,'camera_ready':True,'camera_fps':12,'camera_marker_all':[{'id':4,'station':'D4','eligible_area':True}],'ai':{'ready':True,'label':None,'score':None},'status':{'mode':'IDLE','sensor':True,'audio':True,'motors':True,'calibrated':True,'payload':'','handoff_seconds':0},'nodes':cfg['nodes'],'edges':cfg['edges'],'stations':cfg['marker_ids']}
sent=[]
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path='/usr/bin/chromium',headless=True,args=['--no-sandbox']);page=browser.new_page(viewport={'width':1440,'height':1000});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
    fixture="<script>window.mockState="+json.dumps(state)+";window.sent=[];window.fetch=async function(path,opts){if(path==='/api/confirm_payload'){let b=JSON.parse(opts.body);window.sent.push(b.payload);window.mockState.status.payload=b.payload;return new Response(JSON.stringify({message:'Robot acknowledged payload'}),{status:200})}return new Response(JSON.stringify(window.mockState),{status:200})};</script>"
    page.set_content((root/'hub/index.html').read_text().replace('<head>','<head>'+fixture,1));page.wait_for_timeout(500)
    assert page.locator('#confirmPayload').is_disabled();assert page.locator('#operationsCameraSlot #sharedCameraPanel').is_visible()
    page.evaluate("Object.assign(mockState.ai,{label:'URGENT',candidate:'URGENT',score:.93})");page.wait_for_timeout(500);assert 'Priority handling' in page.locator('#detectedLabel').inner_text();assert page.locator('#confirmPayload').is_enabled();page.locator('#confirmPayload').click();page.wait_for_timeout(450);assert page.evaluate('sent')==['URGENT'];assert 'Confirmed' in page.locator('#payloadCheck').inner_text();assert 'ID 4 (D4)' in page.locator('#markerInfo').inner_text()
    page.evaluate("Object.assign(mockState.ai,{label:null,candidate:null,ambiguous:true})");page.wait_for_timeout(450);assert page.locator('#confirmPayload').is_disabled();assert 'Multiple labels' in page.locator('#detectedLabel').inner_text()
    page.evaluate("Object.assign(mockState.ai,{label:'FRAGILE',candidate:'FRAGILE',ambiguous:false,score:.89})");page.wait_for_timeout(450);assert page.locator('#confirmPayload').is_enabled();page.locator('#confirmPayload').click();page.wait_for_timeout(450);assert page.evaluate('sent')==['URGENT','FRAGILE']
    page.locator('[data-module="camera"]').click();page.wait_for_timeout(450);assert page.locator('#visionCameraSlot #sharedCameraPanel').is_visible();page.locator('[data-module="operations"]').click();page.wait_for_timeout(450);assert page.locator('#operationsCameraSlot #sharedCameraPanel').is_visible();assert not errors,errors
    browser.close();print('PASS: browser automatic Priority/Fragile, exact payload commands, ACK confirmation, ambiguity block, ArUco ID and shared camera navigation')
