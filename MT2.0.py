
#!/usr/bin/env python3
import cv2
import numpy as np
import pygame
from datetime import datetime
import os
from pathlib import Path
import smbus2
import math
import time
import subprocess
import spidev
import json
import tkinter as tk
from tkinter import filedialog
import threading
import RPi.GPIO as GPIO
import pygame_menu
import asyncio
import serial
import struct
import subprocess
import pynmea2
import getpass
import glob
global angle
global video_writer
global reticle_x, reticle_y
global screen_size
# Ініціалізація Pygame

BLOCK_DEVICE = Path("/dev/sda1")
MOUNT_POINT = Path("/mnt/usb")

pygame.init()
#screen = pygame.display.set_mode((800, 480), pygame.RESIZABLE)
screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
pygame.display.set_caption("Spaceray Thermal Camera")
font = pygame.font.SysFont("Arial", 30)

output_folder = "/home/raspberry/Desktop/Python_projects/thermal/video_archive"
os.makedirs(output_folder, exist_ok=True)

GPIO.setmode(GPIO.BCM)


current_reticle_index = 0
reticle_images = ["/home/raspberry/Desktop/Python_projects/MT2.0/green_reticle_no_background.png", "/home/raspberry/Desktop/Python_projects/MT2.0/reticle.png"]
reticle_size = (350,350)
reticle_surfaces = [
    pygame.transform.scale(pygame.image.load(path), reticle_size)
    for path in reticle_images]

image1 = pygame.image.load("reticle.png")  
image2 = pygame.image.load("green_reticle_no_background.png")

LOGO_PATH = "spaceray_logo.png"
#RETICLE_PATH = "reticle.png"
RETICLE_PATH = "green_reticle_no_background.png"
POSITION_FILE = "/home/raspberry/Desktop/Python_projects/thermal/reticle_position.json"
logo = pygame.image.load(LOGO_PATH)
logo = pygame.transform.scale(logo, (1200, 400))

ZERO_FILE = "/home/raspberry/Desktop/Python_projects/thermal/sensor_zero.json"
az_zero = 0
cor_zero = 0

reticle = reticle_surfaces[0]  # Центрування прицільної сітки

spi = spidev.SpiDev()
spi.open(0, 0)  # SPI0, Chip Select 0
spi.max_speed_hz = 500000  # Швидкість SPI
spi.mode = 0b00  # Полярність і фаза
# Константи
ADC_MAX = 4095  # Максимальне значення ADC
ANGLE_MAX = 360  # Максимальний кут у градусах

GPS_PORT = "/dev/ttyAMA0"  #Будемо використовувати змінні с GPS для дальноміра
GPS_BAUDRATE = 38400
ser_gps = serial.Serial(GPS_PORT, GPS_BAUDRATE, timeout=1.0)

#ser = serial.Serial(
    #port="/dev/ttyUSB0",
    #baudrate=38400,
    #timeout=1
#)

global frame

gps_data = {
    "latitude": "--",
    "longitude": "--",
    "altitude": "--",
    "satellites": "--"
    }
target_cordinate = (0.0, 0.0, 0.0)

USE_SIGNED_ANGLE = True
def adc_to_angle(adc_value):
    # Перетворення значення ADC у кут (0°–360°)
    angle = (adc_value / ADC_MAX) * ANGLE_MAX
    # Перетворення в діапазон -180° до 180°
    if USE_SIGNED_ANGLE and angle > 180:
        angle -= 360
        print("angle", angle)
    return round(angle)

def read_adc_and_convert():
    response = spi.xfer2([0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    adc1 = (response[0] << 8) | response[1]  # Перше значення ADC
    adc2 = (response[2] << 8) | response[3]  # Друге значення ADC
    adc3 = (response[4] << 8) | response[5]
    # Обчислення кутів
    angle1 = adc_to_angle(adc1)
    angle2 = adc_to_angle(adc2)
    voltage = (adc3 / 4096) * 3.3
    print("adc1", adc1)
    print("adc2", adc2)
    return angle1, angle2

az_prev_raw = None
az_turns = 0
el_prev_raw = None
el_turns = 0

def update_extended_angle(prev_angle, turns, raw_angle):
    if prev_angle is None:
        extended = raw_angle
    else:
        delta = raw_angle - prev_angle
        if delta < -180:
            turns += 1
        elif delta > 180:
            turns -= 1
        extended = raw_angle + turns * 360

    # робимо циклічність по 2160 (тобто % 2160)
    extended %= 2160

    # переводимо у кут ВАЛА (бо редуктор 1:6)
    shaft_angle = extended / 6.0

    # нормалізація у діапазон -180…+180
    signed_val = ((shaft_angle + 180) % 360) - 180
    signed_val = round(signed_val)
    
    if -1 < signed_val < 1:
        signed_val = 0

    return raw_angle, turns, signed_val, extended

def open_archive_folder(path):
    try:
        subprocess.run(['xdg-open', path], check=True)
    except Exception as e:
        print(f"Couldn't open file {e}")

# Змінні стану
recording = False
azimuth = 90  # Статичний азимут для емуляції
course = 0  # Статичний курс для емуляції
smoothed_azimuth = None
smoothed_course = None

step = 1
blink = False
last_blink_time = time.time()
blink_interval = 0.5

cameras = ["/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1:1.0-video-index0",
    "/dev/v4l/by-path/platform-xhci-hcd.0-usb-0:1:1.0-video-index0",]
#assert len(cameras) >= 2
cameras = [os.path.realpath(p) for p in cameras]
print(len(cameras))
def open_cam(dev):
    cap = cv2.VideoCapture(dev)  # бекенд v4l2
    if not cap.isOpened():
        raise RuntimeError(f"Не вдалось відкрити {dev}")
    return cap

CAMERA_INDEX_FILE = "/home/raspberry/Desktop/Python_projects/thermal/last_camera.json"
def load_last_camera_index(total: int, default: int = 0) -> int:
    try:
        with open(CAMERA_INDEX_FILE, "r") as f:
            idx = int(json.load(f).get("index", default))
        if 0 <= idx < total:
            return idx
    except Exception:
        pass
    return default
#cap = open_first_camera()
active_idx = 0
cap = open_cam(os.path.realpath(cameras[active_idx]))
camera_select = active_idx
#cap = cv2.VideoCapture(0)
ret, frame = cap.read()
if not cap.isOpened():
    print("Error: Камера не відкрилася.")
    exit()

def save_last_camera_index(idx: int) -> None:
    try:
        with open(CAMERA_INDEX_FILE, "w") as f:
            json.dump({"index": int(idx)}, f)
    except Exception as e:
        print(f"save_last_camera_index error: {e}")
        
def switch_camera():
    global cap, active_idx, camera_select, cameras, menu_active
    cap.release()
    active_idx += 1
    if active_idx > len(cameras) - 1:
        active_idx = 0
    cap = open_cam(os.path.realpath(cameras[active_idx]))
    camera_select = active_idx
    save_last_camera_index(active_idx)
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))

frame_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
frame_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

# Створення кнопок
buttons = [
    #{"rect": pygame.Rect(20, 430, 120, 30), "text": "Запис", "action": "record"},
    #{"rect": pygame.Rect(160, 430, 120, 30), "text": "Сітка", "action": "change_reticle"},
    #{"rect": pygame.Rect(300, 430, 120, 30), "text": "Архів", "action": "open_archive"},
    #"rect": pygame.Rect(440, 430, 120, 30), "text": "Вихід", "action": "exit"},
    #{"rect": pygame.Rect(700, 390, 50, 30), "text": "↑", "action": "move_up"},
    #{"rect": pygame.Rect(700, 430, 50, 30), "text": "↓", "action": "move_down"},
    #{"rect": pygame.Rect(650, 430, 50, 30), "text": "←", "action": "move_left"},
    #{"rect": pygame.Rect(750, 430, 50, 30), "text": "→", "action": "move_right"},
    #{"rect": pygame.Rect(800, 430, 120, 30), "text": "Обрати приціл", "action": "choose_reticle"}
]

def draw_text_box(
    surface, text, x, y, font,
    text_color=(50,255,50),
    border_color=(0,0,0),
    bg_color=(0,0,0),
    pad=6,
    border_width=2,
    bg_alpha=180  # напівпрозорий фон, 0..255; постав None, щоб фон не малювати
):
    rendered = font.render(text, True, text_color)
    w, h = rendered.get_size()
    rect = pygame.Rect(x - pad, y - pad, w + 2*pad, h + 2*pad)

    # фон із прозорістю
    if bg_alpha is not None:
        box = pygame.Surface((rect.width, rect.height), pygame.SRCALPHA)
        box.fill((*bg_color, bg_alpha))
        surface.blit(box, rect.topleft)

    # рамка (чорна)
    pygame.draw.rect(surface, border_color, rect, border_width)

    surface.blit(rendered, (x, y))
    return rect

# Функція для малювання кнопок
def draw_button(surface, button, active=False, blink=False ):
    color = (0, 150, 0) if active else (50, 50, 50)
    pygame.draw.rect(surface, color, button["rect"], border_radius=8)
    label = font.render(button["text"], True, (255, 255, 255))
    label_rect = label.get_rect(center=button["rect"].center)
    surface.blit(label, label_rect)
    
    if active and blink:
        dot_radius = 5
        dot_color = (255, 0, 0)
        dot_x = button["rect"].right - 130
        dot_y = button["rect"].centery
        pygame.draw.circle(surface, dot_color, (dot_x, dot_y), dot_radius) 

# Функція для запису відео
out = None
video_writer = None
current_file_index = 1
recording = False

def draw_rec_indicator(surface, x=20, y=20):
    if recording and blink:
        pygame.draw.circle(surface, (255, 0, 0), (x,y), 10)
        surface.blit(font.render("REC", True,(255,0,0)),(x + 15, y - 10))

def get_usb_mount_path_test():
    media_base = "/media"
    #media_base = "/mnt/usb"
    if os.path.exists(media_base):
        for user_folder in os.listdir(media_base):
            user_path = os.path.join(media_base, user_folder)
            if os.path.isdir(user_path):
                for device_folder in os.listdir(user_path):
                    device_path = os.path.join(user_path, device_folder)
                    if os.path.ismount(device_path):
                        return device_path
    return None

def get_mountpoints():
    """
    Get mount points for USB devices using lsblk.
    Filters out internal drives like eMMC and SATA.
    Returns a list of mount paths.
    """
    result = subprocess.run(['lsblk', '-o', 'NAME,MOUNTPOINT,MODEL,RM,TYPE', '-J'],
    stdout=subprocess.PIPE, text=True)
    data = json.loads(result.stdout)

    usb_mounts = []  

    for dev in data['blockdevices']:  
        if dev.get('rm') != True:  
            continue  
        if 'children' in dev:  
            for part in dev['children']:  
                mountpoint = part.get('mountpoint')  
                if mountpoint:  
                    usb_mounts.append(mountpoint)  

    return usb_mounts

def get_usb_mount_path():
    """
    Try to detect the mount point of a USB device.
    1. Check /media/<user>
    2. Fallback: scan lsblk removable devices
    Returns: the first valid mount path or None
    """
    username = getpass.getuser()
    media_root = Path(f"/media/{username}")

    try:  
        with open("/proc/mounts", "r") as f:  
            mounts = f.readlines()  
    except Exception as e:  
        print(f"Error reading /proc/mounts: {e}")  
        return None  

    for line in mounts:  
        parts = line.split()  
        if len(parts) >= 2:  
            mount_point = parts[1]  
            if mount_point.startswith(str(media_root)):  
                p = Path(mount_point)  
                if p.is_dir():  
                    return str(p)  

    # Fallback: return first removable mount path  
    usb_mounts = get_mountpoints()  
    if usb_mounts:  
        return usb_mounts[0]  

    return None

def start_recording():
    global recording ,video_writer, frame
    if not recording:
        usb_path = get_usb_mount_path()
        if not usb_path:
            print("USB flash drive not found")
            usb_path = "/mnt/usbdrive"
        video_folder = os.path.join(usb_path, "video_archive")
        os.makedirs(video_folder, exist_ok=True)
        current_time = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(video_folder, f"{current_time}.avi")
        frame_width, frame_height = frame.shape[:2]
        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        video_writer = cv2.VideoWriter(output_file, fourcc, 20.0, (frame_width, frame_height))
        
        if not video_writer.isOpened():
            print("Error: VideoWriter не відкрився.")
            video_writer = None
            return False
        print(f"Запис відео розпочато: {output_file}")
        recording = True
        return True
# Функція для зупинки запису
def stop_recording():
    global recording,video_writer
    if recording:
        video_writer.release()
        video_writer = None
        recording = False
        print("Запис відео завершено.")

def load_zeros():
    global az_zero, cor_zero
    try:
        with open(ZERO_FILE, "r") as f:
            d = json.load(f)
            az_zero = int(d.get("az_zero", 0)) % 360
            cor_zero = int(d.get("cor_zero", 0)) % 360
    except Exception:
        az_zero = 0
        cor_zero = 0

load_zeros()

def save_zeros():
    try:
        with open(ZERO_FILE, "w") as f:
            json.dump({"az_zero": az_zero, "cor_zero": cor_zero}, f)
    except Exception as e:
        print(f"save_zeros error: {e}")

def norm360(x: float) -> int:
    x = x % 360
    if x < 0: x += 360
    return int(round(x))

def norm180(x: float) -> int:
    x = (x + 180) % 360 - 180
    if abs(x - 180) < 1e-9:
        x = 180
    return int(round(x))

"""
def zero_az():
    global az_zero, smoothed_azimuth
    az_zero = int(round(smoothed_azimuth)) if smoothed_azimuth is not None else azimuth
    az_zero %= 360
    save_zeros()
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))
    print(f"Az zero set to {az_zero}")
"""
def zero_az():
    global az_zero, az_signed
    az_zero = az_signed
    save_zeros()
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))
    print(f"Az zero set to {az_zero}")

"""
def zero_cor():
    global cor_zero, smoothed_course
    cor_zero = int(round(smoothed_course)) if smoothed_course is not None else course
    cor_zero %= 360
    save_zeros()
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))
    print(f"El zero set to {cor_zero}")
"""

def zero_cor():
    global cor_zero, el_signed
    cor_zero = el_signed
    save_zeros()
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))
    print(f"El zero set to {cor_zero}")
    
# Функція для малювання курсу з підлаштуванням
def draw_course(surface, course, screen_width):
    bar_height = 80  # Висота смуги шкали
    font_course = pygame.font.SysFont("Arial", 35)
    center_x = screen_width // 2
    pygame.draw.rect(surface, (30, 30, 30), (0, 0, screen_width, bar_height))

    for i in range(0, 361, 30):
        x = center_x + (i - course) * (screen_width // 360)  # Динамічне масштабування
        if 0 <= x <= screen_width:
            color = (255, 0, 0) if i == 0 else (255, 255, 255)
            pygame.draw.line(surface, color, (x, 20), (x, bar_height - 10), 2 if i == 0 else 1)
            if i % 30 == 0:
                label = font.render(str(i), True, (255, 255, 255))
                surface.blit(label, (x - 10, 5))
        pygame.draw.line(surface, (255, 0, 0), (center_x, 0), (center_x, bar_height), 2)
        #draw_current_value(screen,center_x,screen.get_height()//20,course,"",font_course)

# Функція для малювання азимута з підлаштуванням
def draw_azimuth(surface, azimuth, screen_width, screen_height):
    bar_width = 40  # Ширина смуги шкали
    font_azimuth = pygame.font.SysFont("Arial", 35)
    bar_x = screen_width - bar_width  # Динамічна позиція смуги
    center_y = screen_height // 2
    pygame.draw.rect(surface, (30, 30, 30), (bar_x, 0, bar_width, screen_height))

    for i in range(0, 361, 30):
        y = center_y + (i - azimuth) * (screen_height // 360)  # Динамічне масштабування
        if 0 <= y <= screen_height:
            color = (255, 0, 0) if i == 0 else (255, 255, 255)
            pygame.draw.line(surface, color, (bar_x + 10, y), (bar_x + bar_width - 10, y), 2 if i == 0 else 1)
            if i % 30 == 0:
                label = font.render(str(i), True, (255, 255, 255))
                surface.blit(label, (bar_x - 30, y - 10))
    pygame.draw.line(surface, (255, 0, 0), (bar_x + 10, center_y), (bar_x + bar_width - 10, center_y), 2)
    #draw_current_value(screen,screen.get_width()//1.2,center_y,azimuth,"",font_azimuth)

def draw_current_value(screen, x, y, value, label, font, color=(50,255,50), bg_color=(0,0,0)):
    text = f"{label} {value:.1f}"
    rendered_text = font.render(text, True, color,bg_color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    pygame.draw.rect(screen, bg_color,(x,y,text_width,text_height))
    screen.blit(rendered_text,(x,y))
    
def draw_current_distance(screen, x, y, value, label, font, color=(50,255,50)):
    text = f"{label}: {value:}m"
    rendered_text = font.render(text, True, color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    screen.blit(rendered_text,(x,y))
    draw_text_box(screen, text, x, y, font, text_color=color)
    
def draw_camera_select(screen, x, y, camera_select, font, color=(50,255,50)):
    if camera_select == 0:
        text = f"Денна камера"
    else:
        text = f"Нічна камера"
    rendered_text = font.render(text, True, color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    screen.blit(rendered_text,(x,y))
    draw_text_box(screen, text, x, y, font, text_color=color)
    
def draw_datetime(surface, x, y, font, color=(50,255,50)):
    current_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rendered_text = font.render(current_time, True, color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    surface.blit(rendered_text,(x,y))
    draw_text_box(surface, datetime.now().strftime("%Y-%m-%d %H:%M:%S"), x, y, font, text_color=color)
    
def draw_data_angle(screen, x, y, value, label, font, color=(50,255,50)):
    if value is None:
        display_text = "--"
    else:
        display_text = value
    text = f"{label}: {display_text:}"
    rendered_text = font.render(text, True, color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    screen.blit(rendered_text,(x,y))
    draw_text_box(screen, f"{label}: {display_text}", x, y, font, text_color=color)

async def read_gps():
    global gps_data
    while True:
        try:
            nmea_str = ser_gps.readline().decode().strip()
            if "GPGGA" in nmea_str:
                try:
                    msg = pynmea2.parse(nmea_str)
                    latitude = round(msg.latitude,6)
                    longitude = round(msg.longitude,6)
                    if msg.altitude != None:
                        altitude = msg.altitude
                    satellites = msg.num_sats
                    gps_data = {
                        "latitude": f"{latitude}",
                        "longitude": f"{longitude}",
                        "altitude": f"{altitude}",
                        "satellites": f"{satellites}"
                        }
                    print(f"GPS: {gps_data}")
                except Exception as e:
                    print(f"GPS parse error: {e}")
        except Exception as e:
            print(f"GPS read error: {e}")
        await asyncio.sleep(0.5)
        
def draw_gps(surface, x, y, font, gps_data, color=(50,255,50)):
    lat_text = f"{gps_data['latitude']}N"
    rendered_lat = font.render(lat_text, True, color)
    surface.blit(rendered_lat,(x,y))
    
    lon_text = f"{gps_data['longitude']}E"
    rendered_lon = font.render(lon_text, True, color)
    surface.blit(rendered_lon,(x,y + rendered_lat.get_height() + 5))
    
def draw_sea_height(surface, x, y, font, gps_data, color=(50,255,50)):
    alt_text = f"{gps_data['altitude']}m"
    rendered_alt = font.render(alt_text, True, color)
    surface.blit(rendered_alt,(x,y))
    
def draw_satellites(surface, x, y, font, gps_data, color=(50,255,50)):
    sat_text = f"Sat:{gps_data['satellites']}"
    rendered_sat = font.render(sat_text, True, color)
    surface.blit(rendered_sat,(x,y))
    
def draw_target_cordinate(surface, x, y, font, target_cordinates, color=(50,255,50)):
    try:
        lat_text = "{:.6f}N".format(target_cordinates[0])
        lon_text = "{:.6f}E".format(target_cordinates[1])
        alt_text = "{:.2f}m".format(target_cordinates[2])
    
        rendered_lat = font.render(lat_text, True, color)
        rendered_lon = font.render(lon_text, True, color)
        rendered_alt = font.render(alt_text, True, color)
    
        surface.blit(rendered_lat,(x,y))
        surface.blit(rendered_lon,(x,y+rendered_lat.get_height() + 5))
        surface.blit(rendered_alt,(x,y+rendered_lat.get_height() + rendered_lon.get_height() + 10))
    except(ValueError, TypeError) as e:
        print(f"Error render: {e}")
    
    
# Завантаження останньої позиції прицілу
def load_reticle_position():
    try:
        with open(POSITION_FILE, "r") as f:
            
                position = json.load(f)
        return position.get("x", 0), position.get("y",0)
    except FileNotFoundError:
                print(f"File not found, cordinate not found")
                return (800 - 250) // 2, (480 - 250) // 2  
reticle_x, reticle_y = load_reticle_position()

def save_reticle_position(x, y):
    try:
        with open(POSITION_FILE, "w") as f:
            json.dump({"x": x, "y": y}, f)
    except Exception as e:
        print(f"Error save cordinate: {e}")

def calculate_battery_percentage(voltage, min_voltage, max_voltage): #Розрахунок заряду в процентах на основі напруги
    
    if voltage <= min_voltage:
        return 0  # Акумулятор розряджений
    elif voltage >= max_voltage:
        return 100  # Акумулятор повністю заряджений
    else:
        return int((voltage - min_voltage) / (max_voltage - min_voltage) * 100)


def draw_battery_status(screen, percentage, screen_width, screen_height):
    """
    Малюємо індикатор батареї на екрані.
    """
    # Параметри батареї
    width, height = 80, 30  
    margin = 10
    x = screen_width - width - margin
    y = margin
    
    border_color = (50,255,50)  # Білий колір рамки
    fill_color = (50,255,50) if percentage > 20 else (50,255,50)  # Зелений або червоний

    # Малюємо рамку батареї
    pygame.draw.rect(screen, border_color, (x, y, width, height), 2)  # Рамка
    pygame.draw.rect(screen, border_color, (x + width, y + height // 4, 10, height // 2))  # Виступ батареї

    # Малюємо заповнення батареї
    fill_width = int((percentage / 100) * (width - 4))
    pygame.draw.rect(screen, fill_color, (x + 2, y + 2, fill_width, height - 4))
    
    # Виводимо текст із відсотком
    font = pygame.font.SysFont("Arial", 16)
    text = font.render(f"{percentage}%", True, (50,255,50))
    screen.blit(text, (x - 40, y + (height // 4)))
    
def choose_reticle_image(callback):
    
    def open_dialog():
        root = tk.Tk()
        root.withdraw()  # Приховує головне вікно Tkinter
        try:
    # Відкрити діалогове вікно вибору файлу
            file_path = filedialog.askopenfilename(
                title="Виберіть зображення прицілу",
                filetypes=(("Зображення", "*.png*"), ("Усі файли", "*.*"))
            )

    # Завантаження зображення, якщо файл обрано
            if file_path:
                try:
                    new_reticle = pygame.image.load(file_path)
                    new_reticle = pygame.transform.scale(new_reticle, (250, 250))  # Масштабування до потрібного розміру
                    callback(new_reticle)
                except Exception as e:
                    print(f"Помилка завантаження зображення: {e}")
        finally:
            root.destroy()
    threading.Thread(target=open_dialog).start()
    
def update_reticle(new_reticle): # Оновлення кординатів прицілу
    global reticle
    reticle = new_reticle
    
        
options = ["Рух коліматора", "Зміна коліматора", "Запис відео"]

menu_active = False
update_screen = True
running = True


def change_reticle():
    global current_reticle_index, reticle, menu_active
    current_reticle_index = (current_reticle_index + 1) % len(reticle_surfaces)
    reticle = reticle_surfaces[current_reticle_index]
    print(f"Changed reticle: {reticle_surfaces[current_reticle_index]}")
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))

def exit_menu():
    menu.disable()

aim_adjust_mode = False
def toggle_aim_adjust_mode():
    global aim_adjust_mode, menu_active, suppress_enter
    if not aim_adjust_mode:
        aim_adjust_mode = True
        menu_active = False
        
recording_mode = False
def toggle_recording_mode():
    global recording_mode, menu_active
    if not recording_mode:
        recording_mode = True
        menu_active = False
        print("Режим відеозапису увімкнено")
    else:
        recording_mode = False
        print("Режим відеозапису вимкнено")

        
def calculate_target_coordinates(lat1, lon1, alt1, distance, azimuth, elevation):
    # Радіус Землі в метрах
    R_E = 6371000
    
    # Переведення кутів у радіани
    lat1 = math.radians(lat1)
    lon1 = math.radians(lon1)
    azimuth = math.radians(azimuth)
    elevation = math.radians(elevation)
    
    # Горизонтальна відстань (з урахуванням кута нахилу)
    R = distance * math.cos(elevation)
    
    # Зміна висоти
    delta_h = distance * math.sin(elevation)
    
    # Обчислення нових широти і довготи
    delta_phi = R / R_E
    delta_lambda = R / (R_E * math.cos(lat1))
    
    # Переведення назад у градуси
    lat2 = math.degrees(lat1 + delta_phi * math.cos(azimuth))
    lon2 = math.degrees(lon1 + delta_lambda * math.sin(azimuth))
    alt2 = alt1 + delta_h
    
    lat2 = round(lat2, 6)
    lon2 = round(lon2, 6)
    alt2 = round(alt2, 2)
    
    return lat2, lon2, alt2


measured_distance = "--"

continuous_cmd = bytes([0x55, 0xF3, 0x06, 0x00, 0xF5, 0xAA])

# Команда зупинки вимірювань
stop_cmd = bytes([0x55, 0xF3, 0x06, 0x00, 0xF5, 0xAA])

def start_continuous():
    ser_gps.write(continuous_cmd)

def stop_continuous():
    ser_gps.write(stop_cmd)

async def read_distance():
    global measured_distance
    #start_continuous()
    
    while True:
        continuous_cmd = bytes([0x55, 0xF3, 0x06, 0x00, 0xF5, 0xAA])
        ser_gps.write(continuous_cmd)
        if ser_gps.in_waiting < 15:
            await asyncio.sleep(0.1)
            continue
        data = ser_gps.read(15)
        high = data[2]
        low  = data[3]
        
        measured_distance = (high << 8) | low
        #if measured_distance > 4000:
            #measured_distance = "--"
        f"Measured distance: {measured_distance}"
    await asyncio.sleep(1.0)
 
    
menu = pygame_menu.Menu('Головне Меню', 400, 300, theme=pygame_menu.themes.THEME_DARK)
menu_items = [
    menu.add.button('Рух каліматора', toggle_aim_adjust_mode),
    menu.add.button('Зміна каліматора', change_reticle),
    menu.add.button('Перемикання камери', switch_camera),
    menu.add.button('Запис відео', toggle_recording_mode),
    menu.add.button('Виставити 0(Az)', zero_az),
    menu.add.button('Виставити 0(El)', zero_cor),
    menu.add.button('Закрити меню', exit_menu)
]


selected_index = 0

async def main_loop():
    """ Основний цикл з main_prototype_MT2.0.py (перенесений в async) """
    global running, screen, last_blink_time, blink, smoothed_azimuth, smoothed_azimuth, smoothed_course, reticle_x, reticle_y, screen_size, recording, menu_active, measured_distance, gps_data, lat, lon, alt, target_lat, target_lon, target_alt, aim_adjust_mode, recording_mode, active_idx, open_cam, cap, cameras, camera_select, az_prev_raw, az_turns, az_signed, az_extended, el_prev_raw, el_turns, el_signed, el_extended
    screen.fill((0, 0, 0))
    while running:
        
        if menu_active:
            try:
                if menu.is_enabled():
                    menu.update(pygame.event.get())
                    menu.draw(screen)
            except RuntimeError as e:
                menu_active = False
        else:
                #screen.fill((0, 0, 0))
                ret, frame_bgr = cap.read()
                if not ret:
                    print("Кадри не зчитуються.")
                    break
                #if active_idx == 0:
                    #frame_bgr = cv2.flip(frame_bgr, -1)
                if active_idx == 1:
                    frame_bgr = cv2.flip(frame_bgr, -1)
                    frame_bgr = np.rot90(frame_bgr)
                frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                frame = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                frame = np.rot90(frame_bgr)  
                frame_surface = pygame.surfarray.make_surface(frame)
                frame_surface = pygame.transform.scale(frame_surface, screen.get_size())
                screen.blit(frame_surface, (0, 0))
                screen.blit(reticle, (reticle_x, reticle_y))
                current_time = time.time()
                if current_time - last_blink_time >= blink_interval:
                    blink = not blink
                    last_blink_time = current_time
                for event in pygame.event.get():
                    
                    if event.type == pygame.QUIT:
                        save_reticle_position(reticle_x, reticle_y)
                        running = False
                    elif event.type == pygame.VIDEORESIZE:
                        screen_size = (event.w, event.h)
                        screen = pygame.display.set_mode(screen_size, pygame.RESIZABLE)
                        print(f"Розмір екрана змінено: {screen_size}")
                    
                    elif event.type == pygame.KEYDOWN:
                       if event.key == pygame.K_RETURN:
                            menu_active = not menu_active
                            if menu_active:
                                menu.enable()  # Відкриваємо меню
                            else:
                                menu.disable()  # Закриваємо меню
                       elif event.key == pygame.K_1:
                            cap.release()
                            active_idx = 0
                            cap = open_cam(os.path.realpath(cameras[active_idx]))
                            camera_select = 0
                       elif event.key == pygame.K_2:
                            cap.release()
                            active_idx = 1
                            cap = open_cam(os.path.realpath(cameras[active_idx]))
                            camera_select = 1
                                
                    elif event.type == pygame.KEYDOWN:
                        if event.key == pygame.K_DOWN:
                            selected_index = (selected_index + 1) % len(menu_items)
                            menu.select_widget(menu_items[selected_index])  # Переміщаємося вниз по меню
                        elif event.key == pygame.K_UP:
                            selected_index = (selected_index - 1) % len(menu_items)
                            menu.select_widget(menu_items[selected_index])  # Переміщаємося вгору по меню
                            
                        else:
                            if event.key == pygame.K_RETURN:
                                menu_active = not menu_active
                            elif event.key == pygame.K_ESCAPE:
                                save_reticle_position(reticle_x, reticle_y)
                                running = False

                if aim_adjust_mode:
                            #print("Режим налаштування прицілу увімкнено")
                            
                            keys = pygame.key.get_pressed()
                            if keys[pygame.K_UP]:
                            #if event.key == pygame.K_UP:
                                reticle_y = max(reticle_y - step, 0)
                            if keys[pygame.K_DOWN]:
                            #elif event.key == pygame.K_DOWN:
                                reticle_y = min(reticle_y + step, screen.get_height() - reticle.get_height())
                            if keys[pygame.K_LEFT]:
                            #elif event.key == pygame.K_LEFT:
                                reticle_x = max(reticle_x - step, 0)
                            if keys[pygame.K_RIGHT]:
                            #elif event.key == pygame.K_RIGHT:
                                reticle_x = min(reticle_x + step, screen.get_width() - reticle.get_width())
                
                if menu_active and aim_adjust_mode:
                    aim_adjust_mode = False
                    save_reticle_position(reticle_x, reticle_y)
                    print(f"Force save raticle position")
                    menu_active = False
                if menu_active and recording_mode:
                    recording_mode = False
                    menu_active = False
                if recording_mode:
                    start_recording()
                if not recording_mode:
                    stop_recording()
      
                screen.fill((0,0,0))
                #current_azimuth, current_course, battery_voltage = read_adc_and_convert()
                current_azimuth, current_course = read_adc_and_convert()
                az_prev_raw, az_turns, az_signed, az_extended = update_extended_angle(az_prev_raw, az_turns, current_azimuth)
                el_prev_raw, el_turns, el_signed, el_extended = update_extended_angle(el_prev_raw, el_turns, current_course)
                
                azimuth_to_show = norm180(az_signed - az_zero)
                course_to_show = norm180(el_signed - cor_zero)
                print("azimuth_to_show", az_signed)
                print("az_zero", az_signed)
                if smoothed_azimuth is None:
                    smoothed_azimuth = current_azimuth
                else:
                    smoothed_azimuth = 0.1 * current_azimuth + (1 - 0.1) * smoothed_azimuth
                    #smoothed_azimuth = (0.1 * current_azimuth + (1 - 0.1) * smoothed_azimuth)*1.5
                azimuth = current_azimuth
                if smoothed_course is None:
                    smoothed_course = current_course
                else:
                    smoothed_course = 0.1 * current_course + (1 - 0.1) * smoothed_course
                course = current_course
                #rint("course", course)
                #print("azimuth", azimuth)
                #font = pygame.font.SysFont("Arial", 24)
                #text = font.render(f"{measured_distance}", True, (255, 255, 255))
                #screen.blit(text, (800, 800))
            
                
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                frame = cv2.flip(frame, 0)
                frame = np.rot90(frame, k=0)
                frame_surface = pygame.surfarray.make_surface(frame)
                frame_surface = pygame.transform.scale(frame_surface, screen.get_size())
    #screen.blit(frame_surface, (0,40))
                screen.blit(frame_surface, (0,0))
    
    # Накладання прицільної сітки
    
                screen.blit(reticle, (reticle_x, reticle_y))
                #print("reticle_x",reticle_x)
                #print("reticle_y",reticle_y)
                print("measured_distance", measured_distance)
                draw_current_distance(screen,screen.get_width()//3.5,screen.get_height()//1.05,measured_distance,"D",font)
                #draw_course(screen, azimuth, screen_size[0])
                #draw_azimuth(screen, course, screen_size[0], screen_size[1])
                #draw_current_distance(screen,screen.get_width()//1.5,screen.get_height()//1.05,1696,"D",font)
                draw_datetime(screen, screen.get_width()// 1.6, screen.get_height()//1.05, font)
                draw_data_angle(screen, screen.get_width()//7, screen.get_height()//1.05, azimuth_to_show, "Az", font)
                draw_data_angle(screen, screen.get_width()//70, screen.get_height()//1.05, course_to_show, "El", font)
                draw_camera_select(screen, screen.get_width()// 2.5, screen.get_height()//1.05, camera_select, font, color=(50,255,50))
                draw_rec_indicator(screen, screen.get_width() - 100, 30)
                #draw_gps(screen, screen.get_width()//70, screen.get_height()//1.05, font, gps_data)
                #draw_sea_height(screen, screen.get_width()//7, screen.get_height()//1.05, font, gps_data)
                #draw_satellites(screen, screen.get_width()//7, screen.get_height()//1.02, font, gps_data)
                #try:
                    #lat1 = float(gps_data['latitude'])
                    #lon1 = float(gps_data['longitude'])
                    #alt1 = float(gps_data['altitude'])
                    #distance = 2000
                    #azimuth = 60
                    #elevation = 25
    
    # Обчислюємо координати цілі, якщо дані валідні
                    #target_coords = calculate_target_coordinates(lat1, lon1, alt1, distance, azimuth, elevation)
                    #draw_target_cordinate(screen, screen.get_width()//1.3, screen.get_height()//1.08, font, target_coords)
                    #print(f"GPS_target: {target_coords}")
                    #print(f"GPS: {gps_data}")
                #except ValueError:
                    #print("Waiting for valid GPS data...")
    # Запис відео
                if recording and video_writer:
                    correct_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    video_writer.write(correct_frame)
       

    # Меню кнопок
                for button in buttons:
        
                    button["rect"].update(button["rect"].x, screen_size[1] - 50, button["rect"].width, button["rect"].height)
                    draw_button(screen, button, active=recording and button["action"] == "record", blink=blink)
    
                #battery_percentage = calculate_battery_percentage(battery_voltage, 0.0, 3.3)
                #print("battery_percentage", battery_percentage)
    # Малювання індикатора батареї
                screen_width, screen_height = screen.get_size()
                #draw_battery_status(screen, battery_percentage, screen_width, screen_height)                                 
    
                if not isinstance(frame,np.ndarray):
                    print("Error: frame is not np.ndarray")
                if frame is None:
                    print("Error: frame is None")
                elif len(frame.shape) != 3:
                    print(f"Error: frame has wrong length {frame.shape}.")
    
    
                frame_copy = frame.copy()
    #frame_surface = pygame.surfarray.make_surface(processed_frame)
                          
        
        pygame.display.flip()
        await asyncio.sleep(0.01)  # Запобігає високому завантаженню CPU
    
async def main():
    #await asyncio.gather(main_loop(), read_gps())
    await asyncio.gather(main_loop(), read_distance())


# Відображення логотипу на білому фоні перед стартом
#screen.fill((255, 255, 255))
#screen.blit(logo, (400, 340))
#pygame.display.flip()
#pygame.time.wait(2000)

# Ініціалізація положення прицілу
reticle_x, reticle_y = load_reticle_position()

screen_size = screen.get_size()
speed = 5
    

asyncio.run(main())
save_zeros()
gps_coordinates = None
cap.release()
if video_writer:
    video_writer.release()
pygame.quit()
GPIO.cleanup()
#stop_continuous()
ser.close()
#stop_recording()
