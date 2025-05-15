
#!/usr/bin/env python3
import cv2
import numpy as np
import pygame
#from drone_detection import detect_and_track_drones #Бібліотека для відсідковування
from datetime import datetime
import os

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
import pynmea2

global angle
global video_writer
global reticle_x, reticle_y
# Ініціалізація Pygame

pygame.init()
#screen = pygame.display.set_mode((800, 480), pygame.RESIZABLE)
screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
pygame.display.set_caption("Spaceray Thermal Camera")
font = pygame.font.SysFont("Arial", 20)


GPIO.setmode(GPIO.BCM)

BUTTON_PIN = 4
GPIO.setup(BUTTON_PIN, GPIO.IN, pull_up_down = GPIO.PUD_UP)
BUTTON_RETICLE = 26
BUTTON_DOWN = 27
BUTTON_UP = 22
BUTTON_RIGHT = 23
BUTTON_LEFT = 24
BUTTON_MENU = 5
GPIO.setup(BUTTON_RETICLE, GPIO.IN, pull_up_down = GPIO.PUD_UP)
GPIO.setup(BUTTON_DOWN, GPIO.IN, pull_up_down = GPIO.PUD_UP)
GPIO.setup(BUTTON_UP, GPIO.IN, pull_up_down = GPIO.PUD_UP)
GPIO.setup(BUTTON_RIGHT, GPIO.IN, pull_up_down = GPIO.PUD_UP)
GPIO.setup(BUTTON_LEFT, GPIO.IN, pull_up_down = GPIO.PUD_UP)
GPIO.setup(BUTTON_MENU, GPIO.IN, pull_up_down = GPIO.PUD_UP)
current_reticle_index = 0
reticle_images = ["/home/raspberry/Desktop/Python_projects/MT2.0/reticle.png", "/home/raspberry/Desktop/Python_projects/MT2.0/green_reticle_no_background.png", "/home/raspberry/Desktop/Python_projects/MT2.0/new_reticle.png"]
image1 = pygame.image.load("reticle.png")  # Замініть на шлях до першого зображення
image2 = pygame.image.load("green_reticle_no_background.png")
# Завантаження логотипу та прицільної сітки
LOGO_PATH = "spaceray_logo.png"
#RETICLE_PATH = "reticle.png"
RETICLE_PATH = "green_reticle_no_background.png"
POSITION_FILE = "/home/raspberry/Desktop/Python_projects/thermal/reticle_position.json"
logo = pygame.image.load(LOGO_PATH)
logo = pygame.transform.scale(logo, (1200, 400))
#logo_rect = logo.get_rect(center=(screen.get_width()//2,screen.get_height()//2))
#screen.blit(logo,logo_rect.topleft)
#pygame.display.flip()
reticle = pygame.image.load(RETICLE_PATH)
reticle = pygame.transform.scale(reticle, (250, 250))
reticle_x, reticle_y = (1280) // 2, (1024) // 2  # Центрування прицільної сітки

spi = spidev.SpiDev()
spi.open(0, 0)  # SPI0, Chip Select 0
spi.max_speed_hz = 500000  # Швидкість SPI
spi.mode = 0b00  # Полярність і фаза
# Константи
ADC_MAX = 4095  # Максимальне значення ADC
ANGLE_MAX = 360  # Максимальний кут у градусах

PORT = "/dev/ttyUSB0"  # Замініть на актуальний порт, якщо необхідно
BAUDRATE = 38400  # Швидкість обміну даними

# Ініціалізація серійного порту
ser = serial.Serial(PORT, BAUDRATE, timeout=1, rtscts = True)

GPS_PORT = "/dev/ttyS0"  # Замість цього порту виберіть ваш актуальний
GPS_BAUDRATE = 9600
ser_gps = serial.Serial(GPS_PORT, GPS_BAUDRATE, timeout=0.5)

gps_data = {
    "latitude": "--",
    "longitude": "--",
    "altitude": "--",
    "satellites": "--"
    }
target_cordinate = (0.0, 0.0, 0.0)
def adc_to_angle(adc_value):
    # Перетворення значення ADC у кут (0°–360°)
    angle = (adc_value / ADC_MAX) * ANGLE_MAX

    # Перетворення в діапазон -180° до 180°
    #if angle > 180:
        #angle -= 360

    return round(angle)

def read_adc_and_convert():
    # Зчитування 4 байтів (2 значення по 16 біт)
    response = spi.xfer2([0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    adc1 = (response[0] << 8) | response[1]  # Перше значення ADC
    adc2 = (response[2] << 8) | response[3]  # Друге значення ADC
    adc3 = (response[4] << 8) | response[5]

    # Обчислення кутів
    angle1 = adc_to_angle(adc1)
    angle2 = adc_to_angle(adc2)
    voltage = (adc3 / 4096) * 3.3

    return angle1, angle2, voltage


def open_archive_folder(path): #Тестова функція
    try:
        subprocess.run(['xdg-open', path], check=True)
    except Exception as e:
        print(f"Couldn't open file {e}")

# Змінні стану
recording = False
video_writer = None
azimuth = 90  # Статичний азимут для емуляції
course = 0  # Статичний курс для емуляції
smoothed_azimuth = None
smoothed_course = None
output_folder = "/home/raspberry/Desktop/Python_projects/thermal/video_archive"
os.makedirs(output_folder, exist_ok=True)
step = 10
blink = False
last_blink_time = time.time()
blink_interval = 0.5

cap = cv2.VideoCapture(0)
if not cap.isOpened():
    print("Error: Камера не відкрилася.")
    exit()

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

# Функція для малювання кнопок
def draw_button(surface, button, active=False, blink=False ):
    color = (0, 150, 0) if active else (50, 50, 50)
    pygame.draw.rect(surface, color, button["rect"], border_radius=8)
    label = font.render(button["text"], True, (255, 255, 255))
    label_rect = label.get_rect(center=button["rect"].center)
    surface.blit(label, label_rect)
    
   # Малюємо червону точку, якщо запис активний і blink == True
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
def start_recording():
    global recording ,video_writer, frame
    if not recording:
        current_time = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(output_folder, f"{current_time}.avi")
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
    # Червона центральна лінія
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
    
def draw_datetime(surface, x, y, font, color=(50,255,50)):
    current_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rendered_text = font.render(current_time, True, color)
    text_width = rendered_text.get_width()
    text_height = rendered_text.get_height()
    surface.blit(rendered_text,(x,y))
    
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
                return (1280) // 2, (1024) // 2  # Повертаємо позицію за замовчуванням

# Збереження позиції прицілу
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
    width, height = 80, 30  # Розташування та розмір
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
    """
    Відкриває діалогове вікно вибору файлу та завантажує зображення прицілу.
    """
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

def set_option_1():
    print("Опція 1 вибрана")

def set_option_2():
    print("Опція 2 вибрана")
    
def set_option_3():
    global recording
    if not recording:
        start_recording()
    else:
        print("Запис вже йде")

def change_reticle():
    global current_reticle_index, current_reticle, menu_active
    current_reticle_index = (current_reticle_index + 1) % len(reticle_images)
    current_reticle = pygame.image.load(reticle_images[current_reticle_index])
    print(f"Changed reticle: {reticle_images[current_reticle_index]}")
    menu.disable()
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))

def exit_menu():
    global menu_active
    menu_active = False
    pygame.event.post(pygame.event.Event(pygame.USEREVENT))

aim_adjust_mode = False
def toggle_aim_adjust_mode():
    global aim_adjust_mode, menu_active
    if not aim_adjust_mode:
        aim_adjust_mode = True
        menu_active = False  # Закриваємо меню після вибору
        print("Режим налаштування прицілу увімкнено")
    else:
        aim_adjust_mode =False
        print("Режим налаштування прицілу вимкнено")
        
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

def send_command(command):
    ser.write(command.encode('utf-8') + b'\r\n')
def configure_lrf():
    print("Configurate for meters")
    send_command("#D")
    time.sleep(5.0)
measured_distance = "--"
async def read_lidar():
    global measured_distance
    while True:
        send_command("#S")
        await asyncio.sleep(0.5)
        send_command("#D")
        await asyncio.sleep(1.0)
        send_command("#A")
        await asyncio.sleep(1.0)
        if ser.in_waiting >= 8: # Очікуємо повний пакет (11 байтів)
            packet = ser.read(29)
            try:
                db1 = packet[27] 
                db2 = packet[26]
                distance = db2 * 256 + db1
                if distance > 4000:
                    db1 = packet[26] 
                    db2 = packet[25]
                    distance = db2 * 256 + db1
                if distance > 15000 or distance == 0:
                    measured_distance = "--"
                else:
                    measured_distance = distance
            except Exception as e:
                measured_distance = "--"
    await asyncio.sleep(1.0)

distance_mode = False
def measure_distance_option():
    global distance_mode, menu_active
    if not distance_mode:
        distance_mode = True
        menu_active = False
        print("Почато вимірювання")
    else:
        distance_mode = False
        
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

menu = pygame_menu.Menu('Головне Меню', 400, 300, theme=pygame_menu.themes.THEME_DARK)
menu_items = [
    menu.add.button('Рух каліматора', toggle_aim_adjust_mode),
    menu.add.button('Вимір відстані', measure_distance_option),
    menu.add.button('Запис відео', toggle_recording_mode),
    menu.add.button('Закрити меню', exit_menu)
]


selected_index = 0

async def check_buttons():
    """ Асинхронний цикл для перевірки кнопок GPIO """
    global menu_active, selected_index, reticle_x, reticle_y, aim_adjust_mode, recording_mode, distance_mode
    
    button_up_pressed = False
    button_down_pressed = False
    button_select_pressed = False
    button_left_pressed = False
    button_right_pressed = False
    button_menu_pressed = False
    while running:
        #if GPIO.input(BUTTON_MENU) == GPIO.LOW:
            #pygame.time.delay(300)  # Антидребезг кнопки
            #menu_active = not menu_active  # Перемикання стану меню
            #print("Меню", "відкрито" if menu_active else "закрито")
        
        if menu_active and menu_items:
            if GPIO.input(BUTTON_UP) == GPIO.LOW and not button_up_pressed:
                selected_index = (selected_index - 1) % len(menu_items)
                menu.select_widget(menu_items[selected_index])
                button_up_pressed = True
            elif GPIO.input(BUTTON_UP) == GPIO.HIGH:
                button_up_pressed = False

            if GPIO.input(BUTTON_DOWN) == GPIO.LOW and not button_down_pressed:
                selected_index = (selected_index + 1) % len(menu_items)
                menu.select_widget(menu_items[selected_index])
                button_down_pressed = True
            elif GPIO.input(BUTTON_DOWN) == GPIO.HIGH:
                button_down_pressed = False
                
            if menu_active and menu.is_enabled():
                if GPIO.input(BUTTON_MENU) == GPIO.LOW and not button_select_pressed:
                    print(f"selected_index:{selected_index}, type: {type(selected_index)}")
                    print(f"menu_items length: {len(menu_items)}")
                    menu_items[selected_index].apply()
                    menu_active = False
                    button_select_pressed = True
                elif GPIO.input(BUTTON_MENU) == GPIO.HIGH:
                    button_select_pressed = False
            
            
        if GPIO.input(BUTTON_MENU) == GPIO.LOW and not button_select_pressed:
            print(f"BUTTON_MENU pushed, menu_active: {menu_active}, aim_adjust_mode: {aim_adjust_mode}")
            #if not menu_active:
                #print("Menu is active")
                #menu.enable()
                #menu_active = True
            #elif menu.is_enabled():
                #menu.disable()
                #menu_active = False
            if aim_adjust_mode:
                aim_adjust_mode = False  # Вихід з режиму налаштування прицілу
                print("Режим налаштування прицілу вимкнено")
            elif recording_mode:
                recording_mode = False
            elif distance_mode:
                distance_mode = False
            else:
                menu_active = not menu_active
            button_select_pressed = True
        elif GPIO.input(BUTTON_MENU) == GPIO.HIGH:
            button_select_pressed = False
        
        if recording_mode:
            start_recording()
        if not recording_mode:
            stop_recording()
            
        
        if aim_adjust_mode:
            print(f"DEBUG: aim_adjust_mode = {aim_adjust_mode}")
            print(f"DEBUG: BUTTON_UP = {GPIO.input(BUTTON_UP)}, BUTTON_DOWN = {GPIO.input(BUTTON_DOWN)}")
            print(f"DEBUG: BUTTON_LEFT = {GPIO.input(BUTTON_LEFT)}, BUTTON_RIGHT = {GPIO.input(BUTTON_RIGHT)}")
            if GPIO.input(BUTTON_UP) == GPIO.LOW:
                #pygame.time.delay(300)
                print("Рух вгору")
                reticle_y = max(0, reticle_y - 10)  # Рух вгору
                print("reticle_y", reticle_y)
                button_up_pressed = True
            elif GPIO.input(BUTTON_UP) == GPIO.HIGH:
                button_up_pressed = False
            if GPIO.input(BUTTON_DOWN) == GPIO.LOW:
                print("Рух вниз")
                #pygame.time.delay(300)
                reticle_y = min(screen.get_height(), reticle_y + 10)  # Рух вниз
                print("reticle_y", reticle_y)
                button_down_pressed = True
            elif GPIO.input(BUTTON_DOWN) == GPIO.HIGH:
                button_down_pressed = False
            if GPIO.input(BUTTON_LEFT) == GPIO.LOW :
                #pygame.time.delay(300)
                print("Рух вліво")
                reticle_x = max(0, reticle_x - 10)  # Рух вліво
                print("reticle_x", reticle_x)
                button_left_pressed = True
            elif GPIO.input(BUTTON_LEFT) == GPIO.HIGH:
                button_left_pressed = False
            if GPIO.input(BUTTON_RIGHT) == GPIO.LOW and not button_right_pressed:
                #pygame.time.delay(300)
                reticle_x = min(screen.get_width(), reticle_x + 10)  # Рух вправо
                print("reticle_x", reticle_x)
            elif GPIO.input(BUTTON_RIGHT) == GPIO.HIGH:
                button_right_pressed = False
        if not aim_adjust_mode:
            print(f"DEBUG: aim_adjust_mode = {aim_adjust_mode}")
        await asyncio.sleep(0.01)  # Запобігаємо перевантаженню процесора

async def main_loop():
    """ Основний цикл з main_prototype_MT2.0.py (перенесений в async) """
    global running, screen, last_blink_time, blink, smoothed_azimuth, smoothed_azimuth, smoothed_course, reticle_x, reticle_y, screen_size, recording, menu_active, measured_distance, gps_data, lat, lon, alt, target_lat, target_lon, target_alt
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
                
                frame = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                frame = np.rot90(frame_bgr)  
                frame_surface = pygame.surfarray.make_surface(frame)
                frame_surface = pygame.transform.scale(frame_surface, screen.get_size())
                screen.blit(frame_surface, (0, 0))
                current_time = time.time()
                if current_time - last_blink_time >= blink:
                    blink = not blink
                    last_blink_time = current_time
                for event in pygame.event.get():
                    print(event)
                    if event.type == pygame.QUIT:
                        save_reticle_position(reticle_x, reticle_y)
                        running = False
                    elif event.type == pygame.VIDEORESIZE:
                        screen_size = (event.w, event.h)
                        screen = pygame.display.set_mode(screen_size, pygame.RESIZABLE)
                        print(f"Розмір екрана змінено: {screen_size}")
                    elif event.type == pygame.MOUSEBUTTONDOWN: #Подія на спрацюання миші
                        x, y = event.pos
                        for button in buttons:
                            if button["rect"].collidepoint(x, y):
                                action = button["action"]
                                if action == "choose_reticle":
                                    choose_reticle_image(lambda new_reticle: update_reticle(new_reticle))
                                if action == "record":
                                    recording = not recording
                                    if recording:
                            #frame_size = (screen.get_width(), screen.get_height())
                            #start_recording(frame_size)
                                        if not start_recording():
                                            recording = False
                                    else:
                                        stop_recording()
                                elif action == "exit":
                                    running = False
                                elif action == "change_reticle":
                                    reticle_x, reticle_y = (1240 - 100) // 2, (1024 - 100) // 2
                                elif action == "open_archive":
                                    open_archive_folder(output_folder)
                                elif action == "exit":
                                    running = False
                                elif action == "move_up":
                                    reticle_y -= step
                                elif action == "move_down":
                                    reticle_y += step
                                elif action == "move_left":
                                    reticle_x -= step
                                elif action == "move_right":
                                    reticle_x += step
                    elif event.type == pygame.KEYDOWN:
                        if event.key == pygame.K_UP:
                            #reticle_y -= step
                            reticle_y = max(reticle_y - step, 0)
                            print("reticle_y", reticle_y)
                        elif event.key == pygame.K_DOWN:
                            #reticle_y += step
                            reticle_y = min(reticle_y + step, screen.get_height() - reticle.get_height())
                            print("reticle_y", reticle_y)
                        elif event.key == pygame.K_LEFT:
                            #reticle_x -= step
                            reticle_x = max(reticle_x - step, 0)
                            print("reticle_x", reticle_x)
                        elif event.key == pygame.K_RIGHT:
                            #reticle_x += step
                            reticle_x = min(reticle_x + step, screen.get_width() - reticle.get_width())
                            print("reticle_x", reticle_x)
                        elif event.key == pygame.K_ESCAPE:
                            save_reticle_position(reticle_x, reticle_y)
                            running = False

                if GPIO.input(BUTTON_PIN) == GPIO.LOW:
                    if not recording:
                        start_recording()
                        time.sleep(0.2)
                    else:
                        stop_recording()
                        time.sleep(0.2)
            
                if GPIO.input(BUTTON_RETICLE) == GPIO.LOW:
                    change_reticle()
                    time.sleep(0.2)
    
                if GPIO.input(BUTTON_DOWN) == GPIO.LOW:
                    #reticle_y = min(reticle_y + step, screen.get_height() - reticle.get_height())
                    time.sleep(0.2)
        
                if GPIO.input(BUTTON_UP) == GPIO.LOW:
                    #reticle_y = max(reticle_y - step, 0)
                    time.sleep(0.2)
        
                if GPIO.input(BUTTON_RIGHT) == GPIO.LOW:
                    #reticle_x = min(reticle_x + step, screen.get_width() - reticle.get_width())
                    time.sleep(0.2)
        
                if GPIO.input(BUTTON_LEFT) == GPIO.LOW:
                    #reticle_x = max(reticle_x - step, 0)
                    #menu_open = False
                    time.sleep(0.2)
   
                if GPIO.input(BUTTON_MENU) == GPIO.LOW:
        
                    time.sleep(0.2)
      
                screen.fill((0,0,0))   
                current_azimuth, current_course, battery_voltage = read_adc_and_convert()
                
                if smoothed_azimuth is None:
                    smoothed_azimuth = current_azimuth
                else:
                    #smoothed_azimuth = 0.1 * current_azimuth + (1 - 0.1) * smoothed_azimuth
                    smoothed_azimuth = (0.1 * current_azimuth + (1 - 0.1) * smoothed_azimuth)*1.5
                azimuth = smoothed_azimuth
                if smoothed_course is None:
                    smoothed_course = current_course
                else:
                    smoothed_course = 0.1 * current_course + (1 - 0.1) * smoothed_course
                course = smoothed_course
                print("measured_distance", measured_distance)
                if measured_distance is not None:
                    print("measured_distance", measured_distance)    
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
                print("reticle_x",reticle_x)
                print("reticle_y",reticle_y)
    # Курси та азимут
                #draw_course(screen, azimuth, screen_size[0])
                #draw_azimuth(screen, course, screen_size[0], screen_size[1])
                draw_current_distance(screen,screen.get_width()//1.5,screen.get_height()//1.05,measured_distance,"D",font)
                draw_datetime(screen, screen.get_width()// 70, 10, font)
                draw_data_angle(screen, screen.get_width()//70, screen.get_height()//2, azimuth, "Az", font)
                draw_data_angle(screen, screen.get_width()//70, screen.get_height()//3, course, "El", font)
                draw_gps(screen, screen.get_width()//70, screen.get_height()//1.05, font, gps_data)
                draw_sea_height(screen, screen.get_width()//7, screen.get_height()//1.05, font, gps_data)
                draw_satellites(screen, screen.get_width()//7, screen.get_height()//1.02, font, gps_data)
                try:
                    lat1 = float(gps_data['latitude'])
                    lon1 = float(gps_data['longitude'])
                    alt1 = float(gps_data['altitude'])
                    distance = 2000
                    azimuth = 60
                    elevation = 25
    
    # Обчислюємо координати цілі, якщо дані валідні
                    target_coords = calculate_target_coordinates(lat1, lon1, alt1, distance, azimuth, elevation)
                    draw_target_cordinate(screen, screen.get_width()//1.3, screen.get_height()//1.08, font, target_coords)
                    print(f"GPS_target: {target_coords}")
                    print(f"GPS: {gps_data}")
                except ValueError:
                    print("Waiting for valid GPS data...")
    # Запис відео
                if recording and video_writer:
                    correct_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    video_writer.write(correct_frame)
       

    # Меню кнопок
                for button in buttons:
        
                    button["rect"].update(button["rect"].x, screen_size[1] - 50, button["rect"].width, button["rect"].height)
                    draw_button(screen, button, active=recording and button["action"] == "record", blink=blink)
    
                battery_percentage = calculate_battery_percentage(battery_voltage, 0.0, 3.3)
                #print("battery_percentage", battery_percentage)
    # Малювання індикатора батареї
                screen_width, screen_height = screen.get_size()
                draw_battery_status(screen, battery_percentage, screen_width, screen_height)                                 
    
                if not isinstance(frame,np.ndarray):
                    print("Error: frame is not np.ndarray")
                if frame is None:
                    print("Error: frame is None")
                elif len(frame.shape) != 3:
                    print(f"Error: frame has wrong length {frame.shape}.")
    
    # Виклик функції для виявлення та відстеження БПЛА
    #processed_frame, drones = detect_and_track_drones(frame, course, azimuth)
                frame_copy = frame.copy()
    #frame_surface = pygame.surfarray.make_surface(processed_frame)
                          

        pygame.display.flip()
        await asyncio.sleep(0.01)  # Запобігає високому завантаженню CPU

async def main():
    await asyncio.gather(read_lidar(), main_loop(), read_gps())


# Відображення логотипу на білому фоні перед стартом
#screen.fill((255, 255, 255))
#screen.blit(logo, (400, 340))
#pygame.display.flip()
#pygame.time.wait(2000)

# Ініціалізація положення прицілу
reticle_x, reticle_y = load_reticle_position()

screen_size = screen.get_size()
speed = 5
    
# --- Запуск асинхронного циклу ---
asyncio.run(main())

gps_coordinates = None
cap.release()
if video_writer:
    video_writer.release()
pygame.quit()
GPIO.cleanup()
send_command("#F")
ser.close()
#stop_recording()
