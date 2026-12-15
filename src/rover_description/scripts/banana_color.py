"""Simple banana finder for Gazebo: bright-yellow + shape checks (no training).
Tuned on 20 Gazebo head-camera frames (bananas: hue 28-36, sat 130-220; ground sat < 60;
yellow flowers = small and round; pine crates hue ~20; banana zone = big flat rectangle)."""
import numpy as np, cv2
P = dict(h_lo=25, h_hi=38, s_lo=100, v_lo=60, min_area=12, max_area_frac=0.15, min_elong=1.5, round_max_area=150)
def find_bananas(img, p=P):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (p['h_lo'], p['s_lo'], p['v_lo']), (p['h_hi'], 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        a = cv2.contourArea(c)
        if a < p['min_area'] or a > p['max_area_frac']*img.shape[0]*img.shape[1]: continue
        (_, (w, h), _) = cv2.minAreaRect(c); el = max(w,h)/max(1., min(w,h))
        rect_fill = a/max(1., w*h)
        circ = 4*np.pi*a/max(1., cv2.arcLength(c, True)**2)
        if el < p['min_elong'] and (a < p['round_max_area'] or circ > 0.78): continue   # round blob = flower/ball
        if rect_fill > 0.92 and a > 2000: continue                        # big flat rectangle = banana zone / crate face
        x, y, bw, bh = cv2.boundingRect(c); out.append([x, y, x+bw, y+bh])
    return out
