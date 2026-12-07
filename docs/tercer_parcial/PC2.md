# Proyecto final — Carrito Autonomo
---
# Programacion 
## Qué debía lograr hoy

- ⁠[✅] Programar el ESP32 para controlar dos motores DC a través del puente H TB6612FNG
- ⁠[✅] Hacer que junto con una camara el carrito se detectara a base de un qr de 6x6
- [✅] Hacer que la camara detecte la pelota para que el carro llegue a ella
- [✅] Hacer que la camara detecte la porteria para que al momento de llegar a la pelota el carrito pueda meter gol
- [✅] Dejar que el carro al momento de girar para llegar a la pelota, pueda ser lo mas exacto posible y no genere mucho error angular
- [✅] Utilizar la camara de telefono


## Qué usé

- ⁠ESP32 DevKit (ESP32-WROOM-32, USB-C)
- DroidCam
- arUCO qr generator
- ⁠Arduino IDE / PlatformIO con el núcleo ESP32 3.
- ⁠Módulo puente H TB6612FNG
- Cable USB-C para cargar el programa

## Qué hice y qué pasó (evidencia)

Aplicamos lo conosimientos de la clase pasada y lo aplicamos a unestro carrito, con el codigo final logramos que el qr se detecte y señale el punto del carro que queremos que toque la pelota.
Utilizando la detección de color para detectar una pelota amarilla, a la cual le pudimos sacar un centro para despues darle un area.
De igual manera le dimos una area de movimiento para que no salga de la cancha


Señalamos ciertas variables en la camara que se calculan segun el qr, la pelota y la porteria, las cuales son:
- el error del carro a la pelota y de la pelota a la porteria
- El angulo actual del qr y el error angular en base acla pelota
- la velocidad
- La escala
- Y si el carro debera ir a la pelota o a la cancha

![Diagrama del sistema](../recursos/imgs/Cancha.jpeg)

**CODIGO FINAL**
```c
#include <Arduino.h>

"""Plantilla hecha en clase - version cancha 216 x 175 cm, camara a 2.30 m



Instalacion Windows: 
    pip install opencv-contrib-python numpy pyserial

Instalacion MacOS:
    pip3 install opencv-contrib-python numpy pyserial

Pendientes y modificaciones necesarias:

1. Configurar la comunicacion serial con el ESP32 (PUERTO_COM, ID_ROBOT).
2. Calibrar la escala, PIXELES_POR_CM, midiendo la distancia entre dos puntos conocidos en la imagen.
3. Medir el robo y sustituir L y R por los valores correctos.
4. Comprobar orientacion, ver que theta=0 apunta al frente del robot y que los signos de las ruedas son correctos.
5. Implementar el control de motores en el ESP32, usando pwm (ledcattach() y ledcwrite() ).
6. Caracterizar motores, determinar experimentalmente la relacion PWM-velocidad de rueda.
7. Ajustar los parametros del PID (Kp, Ki, Kd, Kp_theta) para obtener un comportamiento estable y rapido.
8. Ajustar limites, estableciendo velocidades maximas y tolerancia de error.
9. Compensar la posicion del frente del robot ya que ahora se mide desde el centro del marcador.
10. Implementar la deteccion de pelota con segmentacion de color como los hicimos en clase con mascaras.
11. Modificar la meta para que sea la pelota y no el centro de la imagen.
    Pista: Recuerden que una vez segmentada la imagen podemos sacar el centro de la pelota con cv2.moments() y luego convertirlo a coordenadas de la imagen.
12. Implementar desplazamiento a porteria una vez que el robot alcance la pelota dentro de una tolerancia establecida, deberá orientarse y desplazarse para llevarla hacia la portería.
    Pista: Consideren implementar una variable de estado que permita distinguir entre aproximarse a la pelota, alinearse con la portería y empujar la pelota.
13. Implementar y verificar juego en equipo, es decir como sera el ataque, si se colocaran en posiciones, si atacara el mas cercano, etc.
    Pistas:
    El detector ArUco ya permite identificar múltiples marcadores mediante sus respectivos ID.
    Conocen las coordenadas de cada robot y de la pelota. ¿Cómo pueden determinar cuál se encuentra más cerca?
    Consideren qué debe hacer un robot cuando otro compañero está mejor posicionado.
    ¿Qué sucede si ambos robots están prácticamente a la misma distancia de la pelota?

"""

import math
import os
import threading
import time

# NUEVO: arregla camaras USB en Windows que se congelan o tardan mucho en abrir (backend MSMF).
# Debe ir ANTES de importar cv2.
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"

import cv2
import numpy as np
import serial

# ============================================================
# 1. PARAMETROS PARA MODIFICAR DURANTE LA CLASE
# ============================================================

## Configuracion de la camara y del robot
# Camara del celular por la red del router. CAMBIAR por la direccion que muestre la app del celular.
# Ejemplos: IP Webcam -> "http://192.168.1.50:8080/video"   DroidCam -> "http://172.19.32.140:4747/video"
CAMARA = "http://172.19.32.140:4747/video"
ANCHO_IMAGEN = 1280

## Configuracion de la comunicacion serial con el ESP32
PUERTO_COM = "COM6"          # NUEVO: el COM del Bluetooth "Carrito" en tu compu
BAUDIOS = 115200
PERIODO_BT_S = 0.05          # 20 Hz: un comando cada 50 ms


## configuracion del robot
ID_ROBOT = 899               # NUEVO: nuestro marcador (6x6, ID 899)
PIXELES_POR_CM = 10.0        # SOLO EJEMPLO: medir durante la clase
L = 8.25                    # cm: MITAD de la distancia entre ruedas (NUEVO: medida de nuestro carrito)
R = 3.25                    # cm: radio de las ruedas (NUEVO: rueda de 65 mm)

# NUEVO (pendiente 9): el ArUco esta centrado sobre el eje de las ruedas.
# Medido en nuestro carro: del centro del ArUco al borde frontal hay 8.5 cm.
OFFSET_FRENTE_CM = 8.1                 # fondo del hueco 6.1 cm + radio de la pelota 2 cm
# NUEVO: el punto de control es la BOCA (el hueco delantero): ahi queda el centro de la pelota
# cuando la llevamos (fondo del hueco a 6.1 cm del eje + radio de la pelota 3.5 cm = 9.6 cm).

# NUEVO (pendiente 2): lado de la parte NEGRA del ArUco, en cm (medirlo con regla).
# Con esto la escala se calcula sola en cada cuadro y ya no hay que medir PIXELES_POR_CM a mano.
TAMANO_MARCADOR_CM = 10.0

# NUEVO (pendiente 10): rango HSV de la pelota. Ajustar en clase con la camara.
# Pelota NARANJA de ping pong. Ajustar con probar_pelota.py segun la luz.
# S y V altos para no confundir el piso de madera.
HSV_BAJO = np.array([10, 170, 150])    # pelota NARANJA (en la foto: H 11-16)
HSV_ALTO = np.array([22, 255, 255])
AREA_MIN_PELOTA = 70                   # px (a 1280 de ancho)
AREA_MAX_PELOTA = 1500                 # con cancha calibrada, manchas mayores no son la pelota
CIRCULARIDAD_MIN = 0.45                # 1.0 = circulo perfecto
# NUEVO: si la camara pierde la pelota o el carro por un momento, usa la ultima posicion conocida
# (y para el carro, la estima con su ultima velocidad) en vez de detenerse.
MEMORIA_S = 0.6

# CANCHA de 216 x 175 cm. Se calibra marcando sus 4 esquinas (tecla k).
# Se dibuja con la escala del ArUco, centrado en la imagen. Clic DERECHO = mover el centro de la cancha.
CANCHA_LARGO_CM = 216.0                # lado horizontal en la imagen
CANCHA_ANCHO_CM = 175.0
ALTURA_CAMARA_CM = 230.0               # del piso al lente
ALTURA_ARUCO_CM = 10.0                 # ESTIMADO: medir del piso al marcador
ALTURA_PELOTA_CM = 2.0                 # centro de la pelota (diametro 4 cm)
ANCHO_PORTERIA_CM = 40.0               # SUPUESTO: medir la porteria
PROFUNDIDAD_GOL_CM = 8.0               # pelota a esta distancia de la linea de meta = gol
CENTRO_CANCHA = None                   # None = centro de la imagen
# NUEVO: CANCHA FISICA. Tecla 'k' y luego clic en las 4 esquinas REALES de la cancha en este orden:
# arriba-izquierda, arriba-derecha, abajo-derecha, abajo-izquierda.
# Copia aqui lo que imprime la consola para no repetirlo cada vez. None = usar el rectangulo virtual.
ESQUINAS_CANCHA = None
MARGEN_CARRO_CM = 12.0                 # distancia minima del centro del carro al borde
MARGEN_META_CM = 4.0                   # el hueco (F1) puede llegar hasta aqui del borde, para sacar pelotas pegadas a la pared
MARGEN_PELOTA_CM = 3.0                 # margen del destino de la pelota al borde

# NUEVO (pendiente 12): porteria rival en pixeles (medirla en la imagen de la camara)
PORTERIA = (600, 240)
DIST_ATRAS_CM = 8.0                    # cm: se coloca esto detras de la pelota (solo si esta del lado equivocado)
RODEAR = True                          # rodea la pelota si esta del lado equivocado
DIST_RODEO_CM = 15.0                   # NUEVO: que tan lejos pasa por el costado al rodear la pelota
DIST_CAPTURA_CM = 3.0                  # NUEVO: pelota a menos de esto de la boca = la tenemos
DIST_PERDIDA_CM = 6.0                  # cm: si la pelota se aleja esto de la boca, vuelve a lanzarse
ANGULO_LANZARSE_RAD = math.radians(90) # rodea solo si de verdad esta del lado equivocado
VEL_CON_PELOTA_CM_S = 13.0             # con la pelota
VEL_ANG_CON_PELOTA = 0.7               # rad/s maximos al girar con la pelota
Kp_theta_con_pelota = 0.7              # correccion hacia la porteria
K_LATERAL = 0.06
RADIO_GOL_CM = 5.0                     # NUEVO: pelota a esta distancia de la porteria = gol, se detiene

# NUEVO (pendiente 13): ID del companero. None si juegan 1 vs 1.
ID_COMPANERO = None

## Parametros del PID
Kp = 1.5                    # NUEVO: mas agresivo para lanzarse por la pelota
Ki = 0.0
Kd = 0.0
Kp_theta = 2.0

## Limites de tolerancia y velocidad


TOLERANCIA_CM = 2.0 # Distancia a la meta en cm para considerar que el robot llego
VEL_LINEAL_MAX_CM_S = 18.0             # mas lento = mas recto con el retraso del WiFi
VEL_ANGULAR_MAX_RAD_S = 3.0 # Velocidad angular maxima del robot en rad/s
VEL_RUEDA_MAX_RAD_S = 10.0 # Velocidad maxima de las ruedas en rad/s
LIMITE_INTEGRAL = 20.0 # Limita cuanto puede acumularse la integral recordemos que podria volverse exponencial 
ANGULO_GIRO_PRIMERO_RAD = math.radians(45) # (ya no se usa: ver ANGULO_ALINEADO_RAD)
# NUEVO: primero gira en su lugar hasta quedar alineado; solo entonces avanza recto.
ANGULO_ALINEADO_RAD = math.radians(10)      # (se usa en la calibracion)
ANGULO_DESALINEADO_RAD = math.radians(35)
# NUEVO: movimiento natural. Ya no se detiene a girar: avanza y gira al mismo tiempo (curva).
# Solo gira en su lugar si la meta esta casi atras (> ANGULO_GIRO_EN_SITIO) o si F2 esta mas cerca.
ANGULO_GIRO_EN_SITIO_RAD = math.radians(100)
# NUEVO: rampa de aceleracion. Evita jalones (picos de corriente) que gastan las pilas y patinan.
ACELERACION_MAX = 30.0                      # rad/s por segundo en cada rueda
Kp_theta_avance = 0.5                       # NUEVO: correccion de angulo MAS SUAVE al avanzar (evita zigzag)
ZONA_MUERTA_ANGULO_RAD = math.radians(4)    # NUEVO: errores menores a esto no se corrigen (va recto)
FILTRO = 0.3                                # menos suavizado = menos retraso
Kd_theta = 0.0                              # NUEVO: derivativo del angulo (lo sube el auto-ajuste si oscila)

# NUEVO: sentido de los motores. Se detectan solos al inicio (CALIBRAR_AL_INICIO).
# SIGNO_AVANCE = -1 si "adelante" mueve el carro con F2 por delante.
# INTERCAMBIAR_RUEDAS = True si al pedir giro a la izquierda gira a la derecha.
SIGNO_AVANCE = 1
INTERCAMBIAR_RUEDAS = True   # NUEVO: detectado en la calibracion de tu carro
CALIBRAR_AL_INICIO = True                   # tecla 'c' para repetir la calibracion
AUTO_AJUSTE = False                         # tecla 'a' para activarlo cuando ya juegue bien
# NUEVO: velocidades minimas de rueda; por debajo de esto los motores no tienen fuerza y el carro se queda corto
VEL_RUEDA_MIN_GIRO = 4.0                    # rad/s al girar en su lugar
VEL_RUEDA_MIN_AVANCE = 3.5                  # rad/s al avanzar
DESFASE_FRENTE_RAD = 0.0     # NUEVO: verificado en foto: el borde superior del ArUco apunta al HUECO (frente)

# ============================================================
# 2. FUNCIONES MATEMATICAS AUXILIARES
# ============================================================

# Funcion para limitar los distintos valores a un rango [minimo, maximo]
def limitar(valor, minimo, maximo):
    return max(minimo, min(valor, maximo))


# Funcion para normalizar un angulo entre -pi y +pi y que no sea de 0 a 2pi
def normalizar_angulo(angulo):
    """Devuelve un angulo equivalente entre -pi y +pi."""
    return math.atan2(math.sin(angulo), math.cos(angulo))

# Funcion para obtener la pose del robot a partir de las esquinas del marcador ArUco
def obtener_pose_aruco(esquinas):
    """Posicion en pixeles y orientacion en radianes (X derecha, Y arriba)."""
    puntos = esquinas.reshape(4, 2)
    centro = puntos.mean(axis=0)
    # Punto medio superior del ArUco
    frente = (puntos[0] + puntos[1]) / 2.0

    # En la imagen, Y crece hacia ABAJO; para el control, Y crece hacia ARRIBA.
    theta = math.atan2(centro[1] - frente[1],
                       frente[0] - centro[0])
    theta = normalizar_angulo(theta + DESFASE_FRENTE_RAD)
    return centro, frente, theta


# NUEVO: CANCHA ---------------------------------------------------------------
rect_actual = None
H_cancha = None          # pixeles -> cm de la cancha fisica
H_inversa = None         # cm -> pixeles
marcando_esquinas = []   # clics mientras se marca la cancha
modo_esquinas = False


def calibrar_cancha_fisica(esquinas):
    """Con las 4 esquinas reales calcula la transformacion pixeles <-> cm y la escala del piso."""
    global H_cancha, H_inversa, PIXELES_POR_CM, PORTERIA
    px = np.array(esquinas, dtype=np.float32)
    cm = np.array([[0, 0], [CANCHA_LARGO_CM, 0], [CANCHA_LARGO_CM, CANCHA_ANCHO_CM], [0, CANCHA_ANCHO_CM]],
                  dtype=np.float32)
    H_cancha = cv2.getPerspectiveTransform(px, cm)
    H_inversa = cv2.getPerspectiveTransform(cm, px)
    lados_px = [np.linalg.norm(px[i] - px[(i + 1) % 4]) for i in range(4)]
    lados_cm = [CANCHA_LARGO_CM, CANCHA_ANCHO_CM, CANCHA_LARGO_CM, CANCHA_ANCHO_CM]
    PIXELES_POR_CM = float(np.mean([a / b for a, b in zip(lados_px, lados_cm)]))
    p = a_pixeles((CANCHA_LARGO_CM, CANCHA_ANCHO_CM / 2))
    PORTERIA = (int(p[0]), int(p[1]))            # centro del lado derecho; clic para cambiarla
    print(f"Cancha fisica calibrada. Escala del piso: {PIXELES_POR_CM:.2f} px/cm")
    print(f"Copia en la plantilla: ESQUINAS_CANCHA = {[tuple(int(v) for v in e) for e in esquinas]}")


def a_cm(punto):
    q = cv2.perspectiveTransform(np.array([[punto]], dtype=np.float32), H_cancha)[0, 0]
    return q


def a_pixeles(punto_cm):
    q = cv2.perspectiveTransform(np.array([[punto_cm]], dtype=np.float32), H_inversa)[0, 0]
    return np.array(q, dtype=float)

def rectangulo_cancha(alto, ancho):
    """Esquinas (x0, y0, x1, y1) de la cancha en pixeles."""
    cx, cy = CENTRO_CANCHA if CENTRO_CANCHA is not None else (ancho / 2, alto / 2)
    mx = CANCHA_LARGO_CM / 2 * PIXELES_POR_CM
    my = CANCHA_ANCHO_CM / 2 * PIXELES_POR_CM
    return (cx - mx, cy - my, cx + mx, cy + my)


def recortar_a_cancha(punto, margen_cm):
    """Mueve el punto al interior de la cancha, dejando margen_cm al borde."""
    if H_cancha is not None:                       # NUEVO: cancha fisica (medida en cm reales)
        u, v = a_cm(punto)
        u = limitar(u, margen_cm, CANCHA_LARGO_CM - margen_cm)
        v = limitar(v, margen_cm, CANCHA_ANCHO_CM - margen_cm)
        return a_pixeles((u, v))
    if rect_actual is None:
        return np.asarray(punto, float)
    x0, y0, x1, y1 = rect_actual
    m = margen_cm * PIXELES_POR_CM
    return np.array([limitar(punto[0], x0 + m, x1 - m), limitar(punto[1], y0 + m, y1 - m)])


def dentro_de_cancha(punto, margen_cm):
    p = recortar_a_cancha(punto, margen_cm)
    return abs(p[0] - punto[0]) < 1 and abs(p[1] - punto[1]) < 1


def destino_seguro():
    """El destino de la pelota siempre dentro de la cancha."""
    return recortar_a_cancha(PORTERIA, MARGEN_PELOTA_CM)


# NUEVO: clic en la pantalla = nuevo destino para la pelota
def al_hacer_clic(evento, x, y, flags, param):
    global PORTERIA, CENTRO_CANCHA, modo_esquinas, marcando_esquinas
    if evento == cv2.EVENT_LBUTTONDOWN and modo_esquinas:          # NUEVO: marcando la cancha fisica
        marcando_esquinas.append((int(x), int(y)))
        nombres = ["arriba-izquierda", "arriba-derecha", "abajo-derecha", "abajo-izquierda"]
        print(f"Esquina {nombres[len(marcando_esquinas) - 1]}: ({x}, {y})")
        if len(marcando_esquinas) == 4:
            calibrar_cancha_fisica(marcando_esquinas)
            modo_esquinas = False
        return
    if evento == cv2.EVENT_LBUTTONDOWN:
        PORTERIA = (int(x), int(y))
        print(f"Nuevo destino de la pelota: PORTERIA = {PORTERIA}")
    elif evento == cv2.EVENT_RBUTTONDOWN:                       # NUEVO: mover la cancha
        CENTRO_CANCHA = (int(x), int(y))
        print(f"Centro de la cancha: CENTRO_CANCHA = {CENTRO_CANCHA}")


# NUEVO: memoria de la ultima pelota y la ultima pose del carro
ultima_pelota = None
t_pelota = 0.0
ultima_pose = None        # (centro, theta, tiempo)


def recordar_pelota(pelota):
    """Si no se ve la pelota, usa la ultima posicion durante MEMORIA_S segundos."""
    global ultima_pelota, t_pelota
    ahora = time.monotonic()
    if pelota is not None:
        ultima_pelota, t_pelota = pelota, ahora
        return pelota, False
    if ultima_pelota is not None and ahora - t_pelota < MEMORIA_S:
        return ultima_pelota, True
    return None, False


def estimar_pose():
    """Si no se ve el ArUco, estima donde va el carro con su ultima velocidad de ruedas."""
    if ultima_pose is None:
        return None
    c0, th0, t0 = ultima_pose
    dt = time.monotonic() - t0
    if dt > MEMORIA_S:
        return None
    izq, der = ruedas_anteriores
    v = R * (izq + der) / 2                      # cm/s
    w = R * (der - izq) / (2 * L)                # rad/s
    th = normalizar_angulo(th0 + w * dt)
    d = v * dt * PIXELES_POR_CM
    c = np.array([c0[0] + d * math.cos(th), c0[1] - d * math.sin(th)])
    return c, th


# NUEVO: suaviza la posicion y el angulo que da la camara (quita el temblor del ArUco)
pose_filtrada = None

def filtrar_pose(centro, theta):
    global pose_filtrada
    if pose_filtrada is None:
        pose_filtrada = (np.array(centro, float), theta)
    else:
        c_ant, th_ant = pose_filtrada
        c = FILTRO * c_ant + (1 - FILTRO) * np.array(centro, float)
        # promedio de angulos sin el salto de -180 a 180
        th = th_ant + (1 - FILTRO) * normalizar_angulo(theta - th_ant)
        pose_filtrada = (c, normalizar_angulo(th))
    return pose_filtrada


# NUEVO (pendiente 9): punto del frente del carro, OFFSET_FRENTE_CM delante del centro del ArUco
def obtener_frente_robot(centro, theta):
    d = OFFSET_FRENTE_CM * PIXELES_POR_CM
    # Y de la imagen crece hacia abajo, por eso se resta el seno
    return np.array([centro[0] + d * math.cos(theta),
                     centro[1] - d * math.sin(theta)])


# NUEVO (pendiente 2): escala a partir del tamano del ArUco (promedio de sus 4 lados en pixeles)
def calcular_escala(esquinas):
    puntos = esquinas.reshape(4, 2)
    lados = [np.linalg.norm(puntos[i] - puntos[(i + 1) % 4]) for i in range(4)]
    return np.mean(lados) / TAMANO_MARCADOR_CM


# NUEVO: distancia entre dos puntos de la imagen, en cm
def distancia_cm(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]) / PIXELES_POR_CM


# NUEVO (pendiente 10): detectar la pelota con mascara de color y sacar su centro con momentos
def detectar_pelota(imagen):
    hsv = cv2.cvtColor(imagen, cv2.COLOR_BGR2HSV)
    mascara = cv2.inRange(hsv, HSV_BAJO, HSV_ALTO)
    mascara = cv2.erode(mascara, None, iterations=1)     # quita puntitos de ruido (NUEVO: 1 vez, no borra la pelota lejana)
    mascara = cv2.dilate(mascara, None, iterations=2)    # recupera el tamano de la pelota

    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in sorted(contornos, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(c)
        if area < AREA_MIN_PELOTA:
            break
        perimetro = cv2.arcLength(c, True)
        if 4 * math.pi * area / (perimetro * perimetro) < CIRCULARIDAD_MIN:
            continue
        M = cv2.moments(c)
        if H_cancha is not None:                  # descarta objetos grandes o fuera de la cancha
            u, v = a_cm((M["m10"] / M["m00"], M["m01"] / M["m00"]))
            if area > AREA_MAX_PELOTA or not (-3 <= u <= CANCHA_LARGO_CM + 3 and -3 <= v <= CANCHA_ANCHO_CM + 3):
                continue
        return np.array([M["m10"] / M["m00"], M["m01"] / M["m00"]]), mascara
    return None, mascara


def corregir_altura(puntos, altura_cm, forma):
    """Proyecta al piso algo que esta a altura_cm (camara mirando recto hacia abajo)."""
    nadir = np.array([forma[1] / 2.0, forma[0] / 2.0])
    k = (ALTURA_CAMARA_CM - altura_cm) / ALTURA_CAMARA_CM
    return nadir + (np.asarray(puntos, float) - nadir) * k


gol = False

def es_gol(pelota):
    """True si la pelota llego a la porteria (medido en cm sobre la cancha)."""
    u, v = a_cm(pelota)
    gu, gv = a_cm(PORTERIA)
    return abs(u - gu) <= PROFUNDIDAD_GOL_CM and abs(v - gv) <= ANCHO_PORTERIA_CM / 2


# NUEVO (pendiente 12): punto detras de la pelota, en linea con la porteria
def punto_detras_pelota(pelota):
    direccion = np.array(PORTERIA, dtype=float) - pelota
    direccion = direccion / np.linalg.norm(direccion)    # vector unitario pelota -> porteria
    return pelota - direccion * DIST_ATRAS_CM * PIXELES_POR_CM


# NUEVO (pendiente 12): decide la meta segun el estado
# Estados: "IR_A_PELOTA" (colocarse detras) y "EMPUJAR" (llevarla a la porteria)
estado = "IR_A_PELOTA"

lanzando = False      # NUEVO: True mientras va directo a la pelota
usar_centro = False   # NUEVO: True al rodear (se controla el centro, no la boca)

def angulo_pelota_porteria(centro, pelota):
    """Diferencia entre 'carro -> pelota' y 'pelota -> porteria'. 0 = la pelota esta justo en el camino."""
    ang_pelota = math.atan2(centro[1] - pelota[1], pelota[0] - centro[0])
    ang_porteria = math.atan2(pelota[1] - PORTERIA[1], PORTERIA[0] - pelota[0])
    return abs(normalizar_angulo(ang_pelota - ang_porteria))


def punto_rodeo(centro, pelota):
    """NUEVO: punto a un costado y atras de la pelota, del lado donde esta el carro."""
    u = np.array(PORTERIA, dtype=float) - pelota
    u = u / np.linalg.norm(u)                 # pelota -> porteria
    n = np.array([-u[1], u[0]])               # perpendicular
    lado = 1.0 if np.dot(centro - pelota, n) >= 0 else -1.0
    return pelota + (n * lado - u) * DIST_RODEO_CM * PIXELES_POR_CM


# NUEVO: la velocidad con la pelota se adapta sola:
# si la pierde, baja 10 %; si la conserva 3 s seguidos, sube 5 % (hasta el maximo).
t_con_pelota = None

def adaptar_velocidad_con_pelota(perdio=False):
    global VEL_CON_PELOTA_CM_S, t_con_pelota
    ahora = time.monotonic()
    if perdio:
        VEL_CON_PELOTA_CM_S = max(8.0, VEL_CON_PELOTA_CM_S * 0.9)
        t_con_pelota = None
        print(f"[auto-ajuste] perdio la pelota -> VEL_CON_PELOTA_CM_S = {VEL_CON_PELOTA_CM_S:.1f}")
    elif t_con_pelota is None:
        t_con_pelota = ahora
    elif ahora - t_con_pelota > 3.0:
        VEL_CON_PELOTA_CM_S = min(VEL_LINEAL_MAX_CM_S * 0.8, VEL_CON_PELOTA_CM_S * 1.05)
        t_con_pelota = ahora
        print(f"[auto-ajuste] la conserva -> VEL_CON_PELOTA_CM_S = {VEL_CON_PELOTA_CM_S:.1f}")


def elegir_meta(boca, pelota, centro):
    """Estados: IR_A_PELOTA (lanzarse o rodear) y CON_PELOTA (llevarla a la porteria)."""
    global estado, lanzando, usar_centro
    usar_centro = False

    if estado == "CON_PELOTA":
        if distancia_cm(boca, pelota) > DIST_PERDIDA_CM:
            estado = "IR_A_PELOTA"
            reiniciar_pid()
            adaptar_velocidad_con_pelota(perdio=True)        # NUEVO: la perdio -> mas despacio
        else:
            if AUTO_AJUSTE:
                adaptar_velocidad_con_pelota()
            return np.array(PORTERIA, dtype=float)

    if distancia_cm(boca, pelota) < DIST_CAPTURA_CM:
        estado = "CON_PELOTA"
        reiniciar_pid()
        return np.array(PORTERIA, dtype=float)

    # Histeresis: se lanza si la pelota esta "en el camino" (< 60 grados), deja de lanzarse si pasa de 100
    angulo = angulo_pelota_porteria(centro, pelota)
    if angulo < ANGULO_LANZARSE_RAD:
        lanzando = True
    elif angulo > math.radians(100):
        lanzando = False

    if lanzando or not RODEAR:
        return pelota                         # LANZARSE directo a la pelota con F1 (el hueco)
    usar_centro = True
    return punto_rodeo(centro, pelota)        # rodearla para quedar atras


def llevar_pelota(centro, theta, pelota):
    """NUEVO: avanza a la porteria SIN dejar de empujar y corrigiendo para que la pelota
    se quede centrada en la boca."""
    # NUEVO: ya no se detiene frente a la porteria: sigue empujando hasta meterla

    destino = destino_seguro()                                   # NUEVO: siempre dentro de la cancha
    ang_porteria = math.atan2(centro[1] - destino[1], destino[0] - centro[0])
    error_theta = normalizar_angulo(ang_porteria - theta)

    # Que tan corrida esta la pelota a la izquierda (+) o derecha (-) del carro, en cm
    dx = (pelota[0] - centro[0]) / PIXELES_POR_CM
    dy = (centro[1] - pelota[1]) / PIXELES_POR_CM
    lateral = -math.sin(theta) * dx + math.cos(theta) * dy

    if abs(error_theta) < ZONA_MUERTA_ANGULO_RAD:     # NUEVO: casi alineado = recto
        error_theta = 0.0
    if abs(lateral) < 1.0:                           # NUEVO: pelota casi centrada = no corregir
        lateral = 0.0
    w = Kp_theta_con_pelota * error_theta + K_LATERAL * lateral
    w = limitar(w, -VEL_ANG_CON_PELOTA, VEL_ANG_CON_PELOTA)
    V = VEL_CON_PELOTA_CM_S * max(0.4, math.cos(error_theta))   # nunca deja de empujar

    izquierda = (V - L * w) / R
    derecha = (V + L * w) / R
    maximo = max(abs(izquierda), abs(derecha))
    if maximo > VEL_RUEDA_MAX_RAD_S:
        izquierda *= VEL_RUEDA_MAX_RAD_S / maximo
        derecha *= VEL_RUEDA_MAX_RAD_S / maximo
    return izquierda, derecha


# NUEVO (pendiente 13): si el companero esta mas cerca de la pelota, el ataca y yo defiendo.
# Empate: ataca el ID menor.
def yo_ataco(mi_pos, pos_companero, pelota):
    if pos_companero is None:
        return True
    mi_dist = distancia_cm(mi_pos, pelota)
    su_dist = distancia_cm(pos_companero, pelota)
    if abs(mi_dist - su_dist) < 2.0:
        return ID_ROBOT < ID_COMPANERO
    return mi_dist < su_dist


# ============================================================
# 3. CONTROL PID DE POSICION (DOS EJES)
# ============================================================

error_anterior = np.zeros(2)
integral = np.zeros(2)
tiempo_anterior = None


# Funcion que para reiniciar el error del PID, borrando el error anterior, la integral y el tiempo anterior.
def reiniciar_pid():
    global error_anterior, integral, tiempo_anterior
    error_anterior = np.zeros(2)
    integral = np.zeros(2)
    tiempo_anterior = None


def pid_posicion(error):
    global error_anterior, integral, tiempo_anterior
    ahora = time.monotonic()
    derivada = np.zeros(2)

    if tiempo_anterior is not None:
        dt = ahora - tiempo_anterior
        if dt > 1e-3:
            derivada = (error - error_anterior) / dt
            integral += error * dt
            integral = np.clip(integral, -LIMITE_INTEGRAL, LIMITE_INTEGRAL)

    error_anterior = error.copy()
    tiempo_anterior = ahora

    # Componentes [Vx, Vy] en cm/s, una vez calibrada la escala.
    velocidad = Kp * error + Ki * integral + Kd * derivada
    return velocidad[0], velocidad[1]


# ============================================================
# 4. CONTROL DE ORIENTACION Y CINEMATICA DIFERENCIAL
# ============================================================
# NUEVO: control "gira primero, luego avanza".
# - El ANGULO se mide desde el CENTRO del carro (el eje), que es sobre lo que gira.
# - La DISTANCIA se mide desde el FRENTE del carro, para que llegue con la parte delantera.
alineado = False
dando_vuelta = False
error_theta_anterior = None
tiempo_theta_anterior = None


def derivada_angulo(error_theta):
    """NUEVO: d(error_theta)/dt para el termino Kd_theta."""
    global error_theta_anterior, tiempo_theta_anterior
    ahora = time.monotonic()
    d = 0.0
    if error_theta_anterior is not None and ahora - tiempo_theta_anterior > 1e-3:
        d = normalizar_angulo(error_theta - error_theta_anterior) / (ahora - tiempo_theta_anterior)
    error_theta_anterior, tiempo_theta_anterior = error_theta, ahora
    return d

# GIRA, ESPERA Y AVANZA RECTO. El video del celular llega con retraso, por eso gira en
# pulsos cortos y espera a ver el resultado antes de volver a corregir.
VEL_GIRO_PULSO = 3.8                     # rad/s de rueda al girar (si no se mueve, subir a 4.2)
RETRASO_CAMARA_S = 0.5                   # <<< EL DELAY: espera para que la camara alcance. Probar 0.3 a 0.9
AVANCE_S = 0.7                           # cuanto avanza antes de volver a esperar
PAUSA_GIRO_S = RETRASO_CAMARA_S          # espera despues de cada giro
fin_avance = 0.0
ANGULO_RECTO_RAD = math.radians(14)      # con menos error que esto empieza a avanzar
ANGULO_REGIRAR_RAD = math.radians(30)    # avanzando, solo vuelve a girar si se desvia mas que esto
CORRECCION_RECTO = 0.6                   # correccion suave al avanzar
W_MAX_RECTO = 0.45                       # rad/s
fin_pulso = 0.0
fin_pausa = 0.0
sentido_pulso = 1.0


def calcular_velocidades_ruedas(centro, frente, theta, meta):
    global alineado, dando_vuelta, fin_pulso, fin_pausa, sentido_pulso, fin_avance
    error = np.array([meta[0] - frente[0], frente[1] - meta[1]]) / PIXELES_POR_CM
    distancia = np.linalg.norm(error)
    if distancia <= TOLERANCIA_CM:
        reiniciar_pid()
        return 0.0, 0.0, error, 0.0

    theta_deseada = math.atan2(centro[1] - meta[1], meta[0] - centro[0])
    error_theta = normalizar_angulo(theta_deseada - theta)
    dando_vuelta = abs(error_theta) > math.radians(90)
    ahora = time.monotonic()

    if ahora < fin_pulso:                                  # girando
        rueda = math.copysign(VEL_GIRO_PULSO, sentido_pulso)
        return -rueda, rueda, error, error_theta
    if ahora < fin_pausa:                                  # esperando a que la camara se actualice
        return 0.0, 0.0, error, error_theta

    if fin_avance <= ahora < fin_avance + RETRASO_CAMARA_S:   # pausa despues de avanzar
        return 0.0, 0.0, error, error_theta

    limite = ANGULO_REGIRAR_RAD if alineado else ANGULO_RECTO_RAD
    if abs(error_theta) > limite:
        alineado = False
        w_giro = R * VEL_GIRO_PULSO / L                    # rad/s del carro
        duracion = limitar(0.7 * abs(error_theta) / w_giro, 0.12, 0.7)
        sentido_pulso = math.copysign(1.0, error_theta)
        fin_pulso = ahora + duracion
        fin_pausa = fin_pulso + PAUSA_GIRO_S
        fin_avance = 0.0
        rueda = math.copysign(VEL_GIRO_PULSO, sentido_pulso)
        return -rueda, rueda, error, error_theta

    alineado = True
    if ahora >= fin_avance:                                # empieza un nuevo tramo recto
        fin_avance = ahora + AVANCE_S
    V = limitar(Kp * distancia, VEL_RUEDA_MIN_AVANCE * R, VEL_LINEAL_MAX_CM_S)
    corr = 0.0 if abs(error_theta) < ZONA_MUERTA_ANGULO_RAD else error_theta
    w = limitar(CORRECCION_RECTO * corr, -W_MAX_RECTO, W_MAX_RECTO)
    return (V - L * w) / R, (V + L * w) / R, error, error_theta


# NUEVO: rampa de aceleracion (suaviza arranques y cambios bruscos)
ruedas_anteriores = [0.0, 0.0]
tiempo_rampa = None

def aplicar_rampa(izquierda, derecha):
    global ruedas_anteriores, tiempo_rampa
    ahora = time.monotonic()
    dt = 0.05 if tiempo_rampa is None else limitar(ahora - tiempo_rampa, 0.0, 0.2)
    tiempo_rampa = ahora
    paso = ACELERACION_MAX * dt
    nuevas = []
    for objetivo, actual in zip((izquierda, derecha), ruedas_anteriores):
        if objetivo == 0.0 and abs(actual) <= paso:
            nuevas.append(0.0)
        else:
            nuevas.append(actual + limitar(objetivo - actual, -paso, paso))
    ruedas_anteriores = nuevas
    return nuevas[0], nuevas[1]


# ============================================================
# NUEVO: CALIBRACION AUTOMATICA DEL SENTIDO DE LOS MOTORES
# Avanza un poco y gira un poco; con la camara revisa si se movio con F1 por delante
# y si giro hacia el lado pedido. Asi F1 siempre queda adelante aunque un motor este al reves.
# ============================================================
cal_fase = "AVANCE" if CALIBRAR_AL_INICIO else "LISTO"
cal_inicio = None        # (tiempo, centro, theta) al empezar cada fase

def calibrar_motores(centro, theta):
    """Devuelve (izquierda, derecha, texto). Cuando termina deja cal_fase = 'LISTO'."""
    global cal_fase, cal_inicio, SIGNO_AVANCE, INTERCAMBIAR_RUEDAS
    ahora = time.monotonic()
    if cal_inicio is None:
        cal_inicio = (ahora, np.array(centro, float), theta)
    t0, c0, th0 = cal_inicio
    dt = ahora - t0

    if cal_fase == "AVANCE":
        if dt < 0.7:
            return 5.0, 5.0, "CALIBRANDO: avanzando..."
        if dt < 1.2:
            return 0.0, 0.0, "CALIBRANDO: midiendo avance..."
        dx = (centro[0] - c0[0]) / PIXELES_POR_CM
        dy = (c0[1] - centro[1]) / PIXELES_POR_CM
        avance = dx * math.cos(th0) + dy * math.sin(th0)     # + = se movio hacia F1
        if abs(avance) < 1.0:
            cal_inicio = None                                  # casi no se movio: repetir
            return 0.0, 0.0, "CALIBRANDO: no se movio, repitiendo (revisa bateria)"
        if avance < 0:
            SIGNO_AVANCE = -SIGNO_AVANCE
        print(f"Calibracion: avance {avance:.1f} cm -> SIGNO_AVANCE = {SIGNO_AVANCE}")
        cal_fase, cal_inicio = "GIRO", None
        return 0.0, 0.0, "CALIBRANDO..."

    if cal_fase == "GIRO":
        if dt < 0.6:
            return -5.0, 5.0, "CALIBRANDO: girando a la izquierda..."
        if dt < 1.1:
            return 0.0, 0.0, "CALIBRANDO: midiendo giro..."
        giro = normalizar_angulo(theta - th0)                  # + = giro a la izquierda
        if abs(giro) < math.radians(5):
            cal_inicio = None
            return 0.0, 0.0, "CALIBRANDO: no giro, repitiendo"
        if giro < 0:
            INTERCAMBIAR_RUEDAS = not INTERCAMBIAR_RUEDAS
        print(f"Calibracion: giro {math.degrees(giro):.0f} grados -> INTERCAMBIAR_RUEDAS = {INTERCAMBIAR_RUEDAS}")
        print(f"Copia en la plantilla: SIGNO_AVANCE = {SIGNO_AVANCE}, INTERCAMBIAR_RUEDAS = {INTERCAMBIAR_RUEDAS}")
        cal_fase, cal_inicio = "LISTO", None
    return 0.0, 0.0, "CALIBRACION LISTA"


# ============================================================
# NUEVO: AUTO-AJUSTE DE Kp, Ki, Kd MIENTRAS JUEGA
# Reglas sencillas (como se hace a mano, pero automatico):
#  - Si el angulo oscila (el error cambia de signo muchas veces)  -> baja Kp_theta y sube Kd_theta
#  - Si gira muy lento                                             -> sube Kp_theta
#  - Si se pasa de la meta (la distancia vuelve a crecer)          -> baja Kp y sube Kd
#  - Si se acerca muy lento                                        -> sube Kp
#  - Si se queda cerca pero sin llegar                             -> sube Ki
# Cada cambio se imprime en la consola para anotarlo en la bitacora.
# ============================================================
historial = []           # (tiempo, error_theta, distancia, girando)
ultimo_ajuste = 0.0
distancia_minima = None

def autoajustar(error_theta, distancia, girando):
    global Kp, Ki, Kd, Kp_theta, Kp_theta_avance, Kd_theta, ultimo_ajuste, distancia_minima, historial
    ahora = time.monotonic()
    historial.append((ahora, error_theta, distancia, girando))
    historial = [h for h in historial if ahora - h[0] < 2.0]     # ultimos 2 segundos
    if ahora - ultimo_ajuste < 1.0 or len(historial) < 10:
        return
    cambios = []

    # 1) Oscilacion del angulo: cuenta cambios de signo con error mayor a 3 grados
    errores = [h[1] for h in historial if abs(h[1]) > math.radians(3)]
    signos = sum(1 for a, b in zip(errores, errores[1:]) if a * b < 0)
    if signos >= 3:
        Kp_theta = max(0.8, Kp_theta * 0.85)
        Kp_theta_avance = max(0.2, Kp_theta_avance * 0.85)
        Kd_theta = min(0.5, Kd_theta + 0.05)
        cambios.append("oscila: baja Kp_theta, sube Kd_theta")

    # 2) Giro lento: girando, error grande y casi no baja en 1 s
    recientes = [h for h in historial if ahora - h[0] < 1.0]
    if recientes and all(h[3] for h in recientes) and abs(recientes[-1][1]) > math.radians(20):
        if abs(recientes[0][1]) - abs(recientes[-1][1]) < math.radians(10):
            Kp_theta = min(4.0, Kp_theta * 1.1)
            cambios.append("gira lento: sube Kp_theta")

    # 3) Distancia: se paso de la meta o se acerca lento
    avanzando = [h for h in recientes if not h[3]]
    if len(avanzando) >= 5:
        d0, d1 = avanzando[0][2], avanzando[-1][2]
        distancia_minima = d1 if distancia_minima is None else min(distancia_minima, d1)
        if d1 > distancia_minima + 2.0 and distancia_minima < 6.0:
            Kp = max(0.5, Kp * 0.9)
            Kd = min(0.5, Kd + 0.05)
            cambios.append("se paso: baja Kp, sube Kd")
            distancia_minima = d1
        elif d1 > 10.0 and (d0 - d1) < 3.0:
            Kp = min(3.0, Kp * 1.1)
            cambios.append("se acerca lento: sube Kp")
        elif TOLERANCIA_CM < d1 < 2 * TOLERANCIA_CM and abs(d0 - d1) < 0.5:
            Ki = min(0.3, Ki + 0.02)
            cambios.append("no termina de llegar: sube Ki")

    if cambios:
        ultimo_ajuste = ahora
        print(f"[auto-ajuste] {', '.join(cambios)} -> Kp={Kp:.2f} Ki={Ki:.2f} Kd={Kd:.2f} "
              f"Kp_theta={Kp_theta:.2f} Kp_theta_avance={Kp_theta_avance:.2f} Kd_theta={Kd_theta:.2f}")


def enviar_bt(bt, izquierda, derecha):
    # NUEVO: corregir el sentido real de los motores (detectado en la calibracion)
    if INTERCAMBIAR_RUEDAS:
        izquierda, derecha = derecha, izquierda
    izquierda *= SIGNO_AVANCE
    derecha *= SIGNO_AVANCE
    izquierda = limitar(izquierda, -10.0, 10.0)
    derecha = limitar(derecha, -10.0, 10.0)

    # Mantener el formato "izquierda,derecha\n" esperado por el ESP32.
    mensaje = f"{izquierda:.2f},{derecha:.2f}\n"
    bt.write(mensaje.encode("ascii"))


class CamaraRed:
    """Lee el video en segundo plano y entrega siempre el cuadro mas nuevo (evita retraso acumulado)."""
    def __init__(self, url):
        self.url = url
        self.captura = cv2.VideoCapture(url)
        self.cuadro = None
        self.nuevo = threading.Event()
        self.activa = True
        self.hilo = threading.Thread(target=self._leer, daemon=True)
        if self.captura.isOpened():
            self.hilo.start()

    def _leer(self):
        while self.activa:
            correcto, imagen = self.captura.read()
            if correcto:
                self.cuadro = imagen
                self.nuevo.set()
            else:                                  # se cayo la red: reconectar
                self.captura.release()
                time.sleep(1.0)
                self.captura = cv2.VideoCapture(self.url)

    def isOpened(self):
        return self.captura.isOpened()

    def read(self):
        if not self.nuevo.wait(0.5):               # sin imagen nueva: no se manda nada y el ESP32 se detiene
            return False, None
        self.nuevo.clear()
        imagen = self.cuadro
        alto, ancho = imagen.shape[:2]
        if ancho != ANCHO_IMAGEN:
            imagen = cv2.resize(imagen, (ANCHO_IMAGEN, round(alto * ANCHO_IMAGEN / ancho)))
        return True, imagen.copy()

    def release(self):
        self.activa = False
        if self.hilo.is_alive():
            self.hilo.join(2.0)
        if not self.hilo.is_alive():
            self.captura.release()


# ============================================================
# 5. CAMARA, DETECTORES Y BUCLE PRINCIPAL
# ============================================================
def principal():
    global gol, estado, PIXELES_POR_CM, DESFASE_FRENTE_RAD, pose_filtrada, cal_fase, cal_inicio, AUTO_AJUSTE, ultima_pose, rect_actual, usar_centro, modo_esquinas, marcando_esquinas  # NUEVO
    if PIXELES_POR_CM <= 0 or R <= 0 or L <= 0:
        raise ValueError("PIXELES_POR_CM, R y L deben ser positivos")

    diccionario_aruco = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_1000)  # NUEVO: 6x6, IDs 0-999
    # NUEVO: parametros para encontrar el ArUco aunque se mueva rapido o este mas lejos
    parametros = cv2.aruco.DetectorParameters()
    parametros.adaptiveThreshWinSizeMin = 3
    parametros.adaptiveThreshWinSizeMax = 33
    parametros.adaptiveThreshWinSizeStep = 6
    parametros.minMarkerPerimeterRate = 0.02
    parametros.polygonalApproxAccuracyRate = 0.05
    detector = cv2.aruco.ArucoDetector(diccionario_aruco, parametros)

    print(f"Abriendo camara {CAMARA}...")
    camara = CamaraRed(CAMARA)
    if not camara.isOpened():
        raise RuntimeError(f"No se pudo abrir {CAMARA}. Revisa que celular y computadora esten en la "
                           "misma red, que la app este transmitiendo y que la direccion sea correcta.")
    fallos = 0
    print("Camara lista.")

    bt = None
    try:
        bt = serial.Serial(PUERTO_COM, BAUDIOS, timeout=0.1, write_timeout=0.1)
        time.sleep(2.0)  # Permitir que se establezca la conexion

        ultimo_envio = time.monotonic() - PERIODO_BT_S
        # NUEVO: clic izquierdo en la imagen = a donde debe llevar la pelota
        if ESQUINAS_CANCHA is not None:                     # NUEVO: cancha fisica guardada
            calibrar_cancha_fisica(ESQUINAS_CANCHA)
        cv2.namedWindow("Control del robot - Practica")
        cv2.setMouseCallback("Control del robot - Practica", al_hacer_clic)

        while True:
            correcto, imagen = camara.read()
            if not correcto:
                # NUEVO: no salir al primer cuadro fallido; reintentar un poco
                fallos += 1
                if fallos > 100:                       # ~3 s sin imagen
                    print("La camara dejo de enviar imagen (revisa cable/puerto USB).")
                    break
                time.sleep(0.03)
                continue
            fallos = 0

            alto, ancho = imagen.shape[:2]
            # NUEVO (pendiente 11): la meta ya no es el centro de la imagen, es la pelota
            pelota, mascara = detectar_pelota(imagen)
            if pelota is not None:
                pelota = corregir_altura(pelota, ALTURA_PELOTA_CM, imagen.shape)
            pelota, pelota_estimada = recordar_pelota(pelota)       # NUEVO: memoria
            rect_actual = rectangulo_cancha(alto, ancho)             # NUEVO: cancha
            meta = None

            esquinas, ids, _ = detector.detectMarkers(imagen)
            seleccionado = None
            companero = None
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(imagen, esquinas, ids)
                for id_marcador, esquina in zip(ids.flatten(), esquinas):
                    if int(id_marcador) == ID_ROBOT:
                        seleccionado = esquina
                    elif ID_COMPANERO is not None and int(id_marcador) == ID_COMPANERO:
                        companero = esquina

            if seleccionado is not None:
                if H_cancha is None:   # NUEVO: con cancha fisica la escala sale del piso, no del ArUco
                    PIXELES_POR_CM = 0.9 * PIXELES_POR_CM + 0.1 * calcular_escala(seleccionado)

            # NUEVO: pose del carro (vista o estimada si se perdio un momento)
            pose = None
            pose_estimada = False
            if seleccionado is not None:
                en_piso = corregir_altura(seleccionado.reshape(4, 2), ALTURA_ARUCO_CM, imagen.shape)
                c_det, _, th_det = obtener_pose_aruco(en_piso.astype(np.float32))
                pose = filtrar_pose(c_det, th_det)                   # menos temblor = menos zigzag
                ultima_pose = (pose[0], pose[1], time.monotonic())
            else:
                pose = estimar_pose()
                pose_estimada = pose is not None

            if pose is not None and pelota is not None:
                centro, theta = pose
                robot = obtener_frente_robot(centro, theta)          # NUEVO: se controla el frente
                frente = robot

                pos_companero = None
                if companero is not None:
                    c2, _, th2 = obtener_pose_aruco(companero)
                    pos_companero = obtener_frente_robot(c2, th2)

                con_pelota = False
                if yo_ataco(robot, pos_companero, pelota):
                    meta = elegir_meta(robot, pelota, centro)
                    con_pelota = (estado == "CON_PELOTA")
                else:
                    # Defender: quedarse a la mitad entre la pelota y nuestra porteria (lado contrario)
                    porteria_propia = np.array([ancho - PORTERIA[0], PORTERIA[1]], dtype=float)
                    meta = (porteria_propia + pelota) / 2

                # NUEVO: la meta nunca fuera de la cancha (el carro no puede salir)
                meta = recortar_a_cancha(meta, MARGEN_META_CM)
                fuera_borde = not dentro_de_cancha(centro, MARGEN_CARRO_CM)
                if fuera_borde and cal_fase == "LISTO":
                    # Se acerco demasiado al borde: regresar hacia dentro antes de cualquier otra cosa
                    con_pelota = False
                    usar_centro = True
                    meta = recortar_a_cancha(centro, MARGEN_CARRO_CM + 10)
                    cv2.putText(imagen, "BORDE: regresando a la cancha", (10, 250),
                                cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 255), 2)

                if cal_fase != "LISTO":
                    # NUEVO: primero calibrar el sentido de los motores
                    izquierda, derecha, texto_cal = calibrar_motores(centro, theta)
                    error = np.zeros(2)
                    error_theta = 0.0
                    cv2.putText(imagen, texto_cal, (10, 175), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
                elif con_pelota:
                    # NUEVO: con la pelota en la boca, llevarla sin soltarla
                    izquierda, derecha = llevar_pelota(centro, theta, pelota)
                    error = np.zeros(2)
                    error_theta = 0.0
                else:
                    punto = centro if usar_centro else robot   # NUEVO: al rodear se controla el centro
                    izquierda, derecha, error, error_theta = calcular_velocidades_ruedas(
                        centro, punto, theta, meta      # NUEVO: centro para girar, boca para llegar
                    )
                    if AUTO_AJUSTE:                                            # NUEVO
                        autoajustar(error_theta, float(np.linalg.norm(error)), not alineado)
                p = tuple(centro.astype(int))

                f = tuple(frente.astype(int))
                t = tuple(meta.astype(int))
                cv2.arrowedLine(imagen, p, f, (0, 255, 255), 3, tipLength=0.3)   # NUEVO: flecha al hueco
                cv2.putText(imagen, "F1", f, cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
                f2 = tuple((2 * centro - frente).astype(int))              # NUEVO: parte trasera
                cv2.circle(imagen, f2, 6, (0, 0, 255), -1)
                cv2.putText(imagen, "F2", f2, cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
                cv2.line(imagen, p, t, (140, 140, 140), 1)
                cv2.putText(imagen, f"Error: ({error[0]:.1f}, {error[1]:.1f}) cm",
                            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
                cv2.putText(imagen, f"Angulo: {math.degrees(theta):.1f} grados  "
                                   f"Error angular: {math.degrees(error_theta):.1f} grados",
                            (10, 50), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
                cv2.putText(imagen, f"Ruedas: {izquierda:.2f}, {derecha:.2f} rad/s",
                            (10, 75), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
                cv2.putText(imagen, f"Escala: {PIXELES_POR_CM:.1f} px/cm",        # NUEVO
                            (10, 125), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
                if dando_vuelta:                                                 # NUEVO
                    cv2.putText(imagen, "DANDO LA VUELTA: F2 mas cerca que F1",
                                (10, 150), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 255), 2)
                cv2.putText(imagen, f"Kp={Kp:.2f} Ki={Ki:.2f} Kd={Kd:.2f} | Kp_th={Kp_theta:.2f} "
                                    f"Kd_th={Kd_theta:.2f} | auto={'SI' if AUTO_AJUSTE else 'NO'}",
                            (10, 200), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 0), 2)   # NUEVO
                if pose_estimada or pelota_estimada:                             # NUEVO
                    cv2.putText(imagen, "Buscando... (usando ultima posicion)",
                                (10, 225), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 165, 255), 2)
                cv2.putText(imagen, f"Estado: {estado}",                         # NUEVO
                            (10, 100), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
            else:
                reiniciar_pid()
                pose_filtrada = None
                izquierda = derecha = 0.0
                cv2.putText(imagen, "MARCADOR / META NO DETECTADOS: ALTO",
                            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)

            # No moverse sin cancha calibrada, al marcar esquinas o despues de un gol
            if H_cancha is not None and cal_fase == "LISTO" and pelota is not None and es_gol(pelota):
                gol = True
            if H_cancha is None or modo_esquinas or gol:
                izquierda = derecha = 0.0
                ruedas_anteriores[:] = [0.0, 0.0]
                cal_inicio = None
                aviso = "GOL! presiona r para seguir" if gol else "Presiona k y marca las 4 esquinas"
                cv2.putText(imagen, aviso, (10, 280), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 255), 2)

            ahora = time.monotonic()
            if ahora - ultimo_envio >= PERIODO_BT_S:
                if cal_fase == "LISTO":
                    izquierda, derecha = aplicar_rampa(izquierda, derecha)   # NUEVO: arranque suave
                enviar_bt(bt, izquierda, derecha)
                ultimo_envio = ahora

            if meta is not None:
                cv2.circle(imagen, tuple(meta.astype(int)), 6, (255, 255, 0), -1)
            if pelota is not None:                                          # NUEVO
                cv2.circle(imagen, tuple(pelota.astype(int)), 10, (0, 255, 0), 2)
            if H_cancha is not None:                                         # NUEVO: cancha fisica
                Lc, Wc, mc = CANCHA_LARGO_CM, CANCHA_ANCHO_CM, MARGEN_CARRO_CM
                borde = [a_pixeles(p) for p in [(0, 0), (Lc, 0), (Lc, Wc), (0, Wc)]]
                interior = [a_pixeles(p) for p in [(mc, mc), (Lc - mc, mc), (Lc - mc, Wc - mc), (mc, Wc - mc)]]
                cv2.polylines(imagen, [np.array(borde, np.int32)], True, (0, 255, 0), 2)
                cv2.polylines(imagen, [np.array(interior, np.int32)], True, (120, 120, 120), 1)
                cv2.putText(imagen, "Cancha FISICA (tecla k = volver a marcar)",
                            tuple(np.array(borde[0], int) + [5, 18]), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 0), 1)
            else:
                x0, y0, x1, y1 = [int(v) for v in rect_actual]
                cv2.rectangle(imagen, (x0, y0), (x1, y1), (255, 255, 255), 2)
                m = int(MARGEN_CARRO_CM * PIXELES_POR_CM)
                cv2.rectangle(imagen, (x0 + m, y0 + m), (x1 - m, y1 - m), (120, 120, 120), 1)
                cv2.putText(imagen, "Cancha virtual: presiona k y marca las 4 esquinas reales",
                            (x0 + 5, y0 + 18), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1)
            for e in marcando_esquinas if modo_esquinas else []:
                cv2.circle(imagen, e, 6, (0, 255, 0), -1)
            if modo_esquinas:
                faltan = ["arriba-izquierda", "arriba-derecha", "abajo-derecha", "abajo-izquierda"][len(marcando_esquinas)]
                cv2.putText(imagen, f"MARCA LA ESQUINA: {faltan}", (10, alto - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
            d = tuple(destino_seguro().astype(int))
            cv2.circle(imagen, d, 12, (0, 0, 255), 2)                        # NUEVO: destino dentro
            cv2.putText(imagen, "DESTINO (clic para cambiar)", (d[0] - 90, d[1] - 18),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 2)
            cv2.imshow("Control del robot - Practica", imagen)
            cv2.imshow("Mascara pelota", mascara)                           # NUEVO: para ajustar HSV

            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord("f"):                                   # NUEVO: voltear el frente 180 grados
                DESFASE_FRENTE_RAD = normalizar_angulo(DESFASE_FRENTE_RAD + math.pi)
                pose_filtrada = None
                print(f"DESFASE_FRENTE_RAD = math.radians({round(math.degrees(DESFASE_FRENTE_RAD))})"
                      "  (copialo en la plantilla)")
            if tecla == ord("r"):                                   # reanudar despues de un gol
                gol, estado = False, "IR_A_PELOTA"
                reiniciar_pid()
            if tecla == ord("c"):                                   # NUEVO: repetir calibracion de motores
                cal_fase, cal_inicio = "AVANCE", None
            if tecla == ord("k"):                                   # NUEVO: marcar cancha fisica
                modo_esquinas, marcando_esquinas = True, []
                print("Marca las 4 esquinas: arriba-izq, arriba-der, abajo-der, abajo-izq")
            if tecla == ord("a"):                                   # NUEVO: auto-ajuste si/no
                AUTO_AJUSTE = not AUTO_AJUSTE
                print("Auto-ajuste", "ACTIVADO" if AUTO_AJUSTE else "DESACTIVADO")
            if tecla == ord(" "):                                   # NUEVO (R6): paro inmediato
                enviar_bt(bt, 0, 0)
                print("PARO: presiona cualquier tecla en la ventana para seguir")
                cv2.waitKey(0)
            if tecla == ord("q"):
                break
    finally:
        if bt is not None and bt.is_open:
            try:
                enviar_bt(bt, 0, 0)
                bt.flush()
            finally:
                bt.close()
        camara.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    principal()


```
 ⁠


## Qué falló y cómo lo resolví

- ⁠*Síntoma:* Se generaba mucho error en la parte de la velocidad angular
- ⁠*Cómo lo encontré:* Al abanzar realizaba unas ondas muy pronunciadas 
- ⁠*Solución:* Vajandole a la velosidad de giro, tomar en cuenta el delay de la camara y del avanze

## Qué aprendí
Aprendi que al momento de programar algo para que actue por su propia cuenta, se tiene que tomar siempre en cuenta el error que inevitablemente va a cometer, para poder realizar calculos de antemano para que el codigo por su cuenta corrija los errores al momento de suceder


## Siguiente paso
Terminar de observar como se detecta el qr e ir calculando los errores para un movimiento mas fluido

---
# Chasis

## Qué debía lograr hoy

- [✅] Mejorar el diseño y la base del carrito
- [✅] Imprimir qr para detección
- [✅] Organizar el interior del carrito
Qué usé

## Qué usé
- Impresora 3D y filamento PLA (verde para la base y para los soportes)
- Pintura naranja
- Software de diseño 3D (Onshape)
- Software laminador (BambuLab)
- 2 motorreductores amarillos tipo TT
- 2 llantas de goma
- 1 rueda loca de apoyo (rueda circular móvil)
- Portapilas 4AA con interruptor de 3 posiciones
- Power bank de 5 V y cable USB
- ESP32 en protoboard
- Módulo controlador de motores (puente H)
- Cables jumper
- Tornillos y tuercas
- Cinta doble cara y cinta aislante
- Celular

## Qué hice y qué pasó (evidencia)


1. Diseño e impresión 3D del chasis**

Para el chasis trabajamos en Onshape, dentro del documento "Carro final", y lo dividimos en tres piezas: los soportes de los motores, la base y la carcasa. Después laminamos las piezas en BambuLab y las imprimimos en PLA: verde para la base y para los soportes de los motores.

Para sujetar los motorreductores TT descargamos un modelo 3D ya hecho, que importamos a Onshape y adaptamos a nuestras medidas. Así no tuvimos que diseñar desde cero la geometría de los soportes, que necesita ajustes precisos.

La base la diseñamos nosotros. Es una placa plana con esquinas achaflanadas y recortes laterales para alojar las llantas. Tiene perforaciones para fijar los soportes de los motores, tiene la rueda de apoyo con tornillos y tuercas, y en la sesquinas tiene unos resaltes los cuales permiten encajar la base junto con la carcasa.

Por último, diseñamos la carcasa que cubre y protege la electrónica. Incluye el compartimento del portapilas y el lugar fijo del interruptor en la parte trasera. Se tuvo que pintar de color naranja debido a que la pelota que ocuparemos es de color verde y el que fueran del mismo color pudo haber causado errores al momento de utilizarlo.



2. Alimentación de los motores

Para los motores usamos un portapilas 4AA, que entrega más corriente que una sola pila y ayuda a que el carrito se mueva con más rapidez y fuerza.

El encendido y apagado se hace con un interruptor simple. Está montado en un lugar fijo en la parte trasera de la carcasa en la superficie, en un espacio tomado en cuenta en el diseño 3D del chasis, por lo que queda firme y accesible.



3. Alimentación y conexiones del control

El ESP32 se alimenta con una power bank de 5 V mediante un cable USB, independiente de los motores. Así los arranques de los motores no afectan al microcontrolador. El ESP32 está montado en una protoboard junto con el módulo controlador de motores, y se conectan con cables jumper.


5. Integración y distribución de componentes

Finalmente integramos todo en el chasis. Los motorreductores quedan en sus soportes verdes a ambos lados, con las llantas hacia afuera. La protoboard con el ESP32 se fijó con cinta doble cara al frente de la base, y el portapilas va detrás. La parte trasera elevada del chasis aloja el portapilas y el interruptor, de modo que el peso queda atrás y cerca de la rueda de apoyo

![Diagrama del sistema](../recursos/imgs/carro.jpeg)

### Componentes del carrito
| Pieza | Material | Cantidad | Función |
|:---:|:---:|:---:|---|
| Base | PLA verde | 1 | Soporta toda la electrónica, los motores y la rueda de apoyo |
| Carcasa | PLA verde | 1 | Cubre la electronica, aloja las portapilas y fija el interruptor |
| Soporte de motor | PLA verde | 2 | Fija cada motorreductor a la base |
| Motorreductor TT | — | 2 | Tracción |
| Llanta 65 mm | Goma / plástico | 2 | Contacto con el piso |
| Rueda loca de apoyo | Metal | 1 | Apoyo trasero y giro sobre su eje |
| Portapilas 4AA con interruptor | - | 1 | Alimenta los motores |
| Power bank 5 V | - | 1 | Alimenta el ESP32 |
| ESP32 con protoboard | - | 1 | Control del carrito |
| Módulo controlador de motores | - | 1 | Maneja los motores desde el ESP32 |

## Qué falló y cómo lo resolví

No huvo ningun error en el armado de este chasis debido a que ya tuvimos la experiencia del primer proyecto, y por aparte pudimos mejorar vastante muestro nuevo diseño

## Qué aprendí
Siempre se puede mejorar un chasis.

## Siguiente paso
Realizar la programación para que el carro pueda moverse por su cuenta
---
# Proyecto final — Qr


## Qué usé

- ESP32 con Bluetooth integrado
- Driver de motores TB6612 (puente H) con dos motorreductores TT
- Portapilas 4AA con interruptor para los motores y power bank de 5 V para el ESP32
- qr arUCO 889

## Qué hice y qué pasó (evidencia)


En la parte superior de la carcasa del carrito colocamos un marcador ArUco del diccionario 6×6, con el identificador 899, centrado sobre el eje de las ruedas. Este código funciona como una "huella" que permite identificar al carrito y conocer en todo momento su posición y su orientación dentro de la cancha.

Para aprovecharlo, conectamos una cámara colocada sobre la cancha. Con ella, el sistema detecta el marcador ArUco y también la pelota, que se reconoce por su color. Programamos esta lógica en Python con la librería OpenCV, en Visual Studio Code. El programa analiza cada imagen de la cámara, calcula la distancia y el ángulo entre el frente del carrito y la pelota, y convierte esa información en velocidades para cada rueda.

Esas velocidades se envían por Bluetooth al ESP32 del carrito, que controla los motores mediante el driver TB6612FNG. Así logramos que el carrito se moviera de forma automática: se orienta hacia la pelota, la controla con el hueco frontal y la lleva al punto que se selecciona en la pantalla, sin salir de los límites de la cancha de 336 × 245 cm.

## Qué falló y cómo lo resolví

- ⁠*Síntoma:* El qr no se detectaba
- ⁠*Cómo lo encontré:* La camara no marcaba nada
- ⁠*Solución:* Mejoramos la calidad de la impreción del qr para mejor detención


## Qué aprendí
Aprendí cómo utilizar una cámara para identificar la posición y orientación de un carrito mediante marcadores ArUco. También comprendí cómo funciona el controlador PID para corregir su movimiento y cómo enviar instrucciones al ESP32 mediante Bluetooth para lograr que el carrito llegue a un objetivo.

## Siguiente paso
Ganar la competencia