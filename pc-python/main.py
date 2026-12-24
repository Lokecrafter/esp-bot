import asyncio
import websockets
import struct
import cv2
import numpy as np
import math

PORT = 8765
ENCODER_STEPS = 128
EXPECTED_SIZE = (ENCODER_STEPS * 2) + (ENCODER_STEPS * 1) # 384 bytes

WINDOW_SIZE = 800
CENTER = WINDOW_SIZE // 2
MAX_DISTANCE_CM = 100  
SCALE = (WINDOW_SIZE / 2) / MAX_DISTANCE_CM 

def draw_empty_screen(status_text="Vantar pa ESP32..."):
    """Skapar en tom skärm med statusmeddelande."""
    img = np.zeros((WINDOW_SIZE, WINDOW_SIZE, 3), dtype=np.uint8)
    cv2.putText(img, status_text, (CENTER - 120, CENTER), 
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return img


async def send_led_data(websocket, closest_angle):
    num_leds = 24
    led_data = bytearray(num_leds * 3)
    
    for i in range(num_leds * 3):
        led_data[i] = 0
    
    # första led 15 grader medurs. Sen går allt medurs
    
    angle_on_ring = ((90 - 360/24) - closest_angle + 720) % 360
    
    idx = math.floor(num_leds * angle_on_ring / 360.0)
    
    print("Closest angle: ", closest_angle, "   Ring angle: ", angle_on_ring, "   Index: ", idx)
    
    led_data[3*idx + 0] = 10 # R
    led_data[3*idx + 1] = 0   # G
    led_data[3*idx + 2] = 0   # B

    await websocket.send(led_data)
    
def draw_robot(img, center, scale, fill_alpha=1):
    # Robotcentrum
    cv2.line(img, (center - 8, center), (center + 8, center), (0, 0, 255), 1)
    cv2.line(img, (center, center - 8), (center, center + 8), (0, 0, 255), 1)

    # --- Slot med diametrar 160 mm och 80 mm, c-c 125 mm (omvandlat till cm * scale) ---
    r1 = (160.0 / 2.0) / 10.0 * scale  # 8.0 cm radie
    r2 = (80.0 / 2.0) / 10.0 * scale   # 4.0 cm radie
    cc = (125.0 / 10.0) * scale        # 12.5 cm centrum-centrum-avstånd

    angle_deg = -90
    theta = math.radians(angle_deg)

    c1 = (float(center), float(center))
    c2 = (
        c1[0] + cc * math.cos(theta),
        c1[1] - cc * math.sin(theta),  # minus för bildkoordinater (uppåt = positiv vinkel)
    )

    c1_pt = (int(round(c1[0])), int(round(c1[1])))
    c2_pt = (int(round(c2[0])), int(round(c2[1])))

    dx = c2[0] - c1[0]
    dy = c2[1] - c1[1]
    dist = math.hypot(dx, dy)

    slot_color = (255, 255, 0)  # Cyan i BGR
    thickness = 2
    
    base_angle = 0
    alpha = 0

    # Bygg polygonpunkter längs yttre bågarna så att hela sloten blir ifylld
    poly_points = []
    if dist > abs(r1 - r2):
        base_angle = math.atan2(dy, dx)
        cos_alpha = max(-1.0, min(1.0, (r1 - r2) / dist))
        alpha = math.acos(cos_alpha)

        # Vinklar för de yttre tangenterna (samma sida om centrumlinjen)
        ang1_pos = base_angle + alpha
        ang1_neg = base_angle - alpha
        ang2_pos = base_angle + alpha
        ang2_neg = base_angle - alpha

        # Båge runt c2 (från -alpha till +alpha)
        arc_steps = 24
        for i in range(arc_steps + 1):
            t = -alpha + (2.0 * alpha) * (i / arc_steps)
            a = base_angle + t
            poly_points.append([
                int(round(c2[0] + r2 * math.cos(a))),
                int(round(c2[1] + r2 * math.sin(a))),
            ])

        # Båge runt c1 (från +alpha runt baksidan till -alpha)
        for i in range(arc_steps + 1):
            t = alpha + (2.0 * math.pi - 2.0 * alpha) * (i / arc_steps)
            a = base_angle + t
            poly_points.append([
                int(round(c1[0] + r1 * math.cos(a))),
                int(round(c1[1] + r1 * math.sin(a))),
            ])

    # Halvtransparent fyllning på en kopia så LiDAR-punkter inte döljs helt
    overlay = img.copy()
    if len(poly_points) >= 3:
        pts = np.array(poly_points, dtype=np.int32).reshape((-1, 1, 2))
        cv2.fillPoly(overlay, [pts], slot_color)
    else:
        cv2.circle(overlay, c1_pt, int(round(r1)), slot_color, -1)
        cv2.circle(overlay, c2_pt, int(round(r2)), slot_color, -1)

    cv2.addWeighted(overlay, fill_alpha, img, 1.0 - fill_alpha, 0, dst=img)

    # Tydlig kontur ovanpå
    cv2.circle(img, c1_pt, int(round(r1)), slot_color, thickness)
    cv2.circle(img, c2_pt, int(round(r2)), slot_color, thickness)

    if dist > abs(r1 - r2):
        for sign in (1, -1):
            tangent_angle = base_angle + sign * alpha
            p1 = (
                int(round(c1[0] + r1 * math.cos(tangent_angle))),
                int(round(c1[1] + r1 * math.sin(tangent_angle))),
            )
            p2 = (
                int(round(c2[0] + r2 * math.cos(tangent_angle))),
                int(round(c2[1] + r2 * math.sin(tangent_angle))),
            )
            cv2.line(img, p1, p2, slot_color, thickness)

    return img


async def handler(websocket):
    print(f"ESP32 ansluten från {websocket.remote_address}! Öppnar LiDAR-vy...")
    
    while True:
        try:
            message = await websocket.recv()
            
            if len(message) != EXPECTED_SIZE:
                # Om vi får ett trasigt paket vid omstart, hoppa bara över det
                # istället för att krascha eller låsa uppläsningen
                continue
            
            format_str = f"<{ENCODER_STEPS}H{ENCODER_STEPS}B"
            unpacked = struct.unpack(format_str, message)
            
            distances = unpacked[0:ENCODER_STEPS]
            valid_flags = unpacked[ENCODER_STEPS:]
            
            img = np.zeros((WINDOW_SIZE, WINDOW_SIZE, 3), dtype=np.uint8)
            
            # Rita referensringar
            for r_cm in [100, 200, 300]:
                r_px = int(r_cm * SCALE)
                cv2.circle(img, (CENTER, CENTER), r_px, (40, 40, 40), 1)
            
            # Robotcentrum
            # cv2.line(img, (CENTER - 8, CENTER), (CENTER + 8, CENTER), (0, 0, 255), 1)
            # cv2.line(img, (CENTER, CENTER - 8), (CENTER, CENTER + 8), (0, 0, 255), 1)
            
            img = draw_robot(img, CENTER, SCALE)
            
            
            closest_dist = MAX_DISTANCE_CM
            closest_angle_deg = 0
            
            valid_count = 0
            for i in range(ENCODER_STEPS):
                if valid_flags[i] >= 1:
                    dist = distances[i]
                    if dist < 10 or dist > MAX_DISTANCE_CM:
                        continue
                    
                    valid_count += 1
                    angle_deg = i * (360.0 / ENCODER_STEPS)
                    angle_rad = np.radians(angle_deg)
                    
                    if closest_dist > dist:
                        closest_dist = dist
                        closest_angle_deg = angle_deg
                        
                    # Spegelvänd och rättvänd (testa med minus framför sin)
                    x = int(CENTER + dist * SCALE * np.cos(angle_rad))
                    y = int(CENTER - dist * SCALE * np.sin(angle_rad))
                    
                    if 0 <= x < WINDOW_SIZE and 0 <= y < WINDOW_SIZE:
                        cv2.circle(img, (x, y), 3, (0, 255, 0), -1)
                        cv2.putText(img, f"v: {angle_deg} r: {dist}", (x + 5, y - 5), 
                                                cv2.FONT_HERSHEY_SIMPLEX, 0.25, (255, 255, 255), 1)
            
            await send_led_data(websocket, closest_angle_deg)
            
            cv2.putText(img, f"Punkter: {valid_count}/128", (15, 30), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            
            cv2.imshow("ESP-Bot Realtime LiDAR", img)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
                
        except websockets.ConnectionClosed:
            print("ESP32 kopplade ifrån. Rensar skärmen...")
            cv2.imshow("ESP-Bot Realtime LiDAR", draw_empty_screen("ESP32 bortkopplad"))
            cv2.waitKey(1)
            break
        except Exception as e:
            print(f"Fel i strömmen: {e}")
            break



async def main():
    # Visa en tom startskärm direkt när servern drar igång
    cv2.imshow("ESP-Bot Realtime LiDAR", draw_empty_screen())
    cv2.waitKey(1)

    while True:
        try:
            # Denna loop gör att servern fortsätter leva även om klienten dör
            async with websockets.serve(handler, "0.0.0.0", PORT, ping_interval=None):
                print(f"Server startad på port {PORT}. Väntar på ESP32...")
                await asyncio.Future() # Kör tills servern stoppas manuellt
        except Exception as e:
            print(f"Serverfel, startar om lyssnaren: {e}")
            await asyncio.sleep(1)

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nProgrammet avslutat av användaren.")
    finally:
        cv2.destroyAllWindows()