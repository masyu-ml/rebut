"""Annotations are drawn on the exact captured frame used for inference."""
def encode_preview(frame, markers=(), boxes=()):
    import cv2, numpy as np
    # Draw on a copy; detector coordinates refer to the unscaled input.
    image=frame.copy(); h,w=image.shape[:2]
    def tag(text,x,y,color):
        font=cv2.FONT_HERSHEY_SIMPLEX; scale=max(.45,min(.7,w/1000)); thick=1
        (tw,th),base=cv2.getTextSize(text,font,scale,thick)
        x=max(0,min(int(x),w-tw-8)); y=max(th+7,min(int(y),h-base-3))
        cv2.rectangle(image,(x,y-th-6),(min(w-1,x+tw+7),y+base+2),color,-1)
        cv2.putText(image,text,(x+3,y-2),font,scale,(255,255,255),thick,cv2.LINE_AA)
    for m in markers:
        pts=np.array(m['corners'],dtype=np.int32).reshape(-1,2)
        color=(200,115,15) if m['eligible_area'] else (100,100,100)
        cv2.polylines(image,[pts],True,color,2,cv2.LINE_AA)
        tag('ArUco '+str(m['id'])+(' / '+m['station'] if m.get('station') else '')+(' (small)' if not m['eligible_area'] else ''),pts[:,0].min(),pts[:,1].min()-4,color)
    for b in boxes:
        x1,y1,x2,y2=[int(v) for v in b['xyxy']]; color=(28,105,217) if b['label']=='URGENT' else (45,140,36)
        cv2.rectangle(image,(x1,y1),(x2,y2),color,2,cv2.LINE_AA)
        tag(('Priority' if b['label']=='URGENT' else 'Fragile')+f" {b['score']:.0%}",x1,y1-4,color)
    # Resize only after drawing so bounding boxes stay aligned.
    if w>960: image=cv2.resize(image,(960,round(h*960/w)))
    ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,82]);return jpeg.tobytes() if ok else None
