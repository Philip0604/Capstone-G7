"""
Deteccion de obstaculos con la imagen de profundidad de la RealSense (sin ROS).

Idea
----
La camara esta a ~25 cm del suelo, asi que gran parte de la imagen de
profundidad es PISO a menos de 5 m. Un umbral "profundidad < 5 m" detectaria el
suelo como obstaculo. En vez de eso:

  1. Calibracion: con el piso despejado se ajusta un PLANO a los puntos 3D del
     suelo (RANSAC + minimos cuadrados). De ahi salen la altura de la camara y
     su inclinacion (pitch) y giro (roll). Se puede promediar sobre varios frames
     y se guarda en un archivo JSON.
  2. Deteccion: cada pixel de profundidad se pasa a un punto 3D y se calcula su
     ALTURA SOBRE EL PISO. Es obstaculo si:
        altura_min + tolerancia_por_metro * distancia < altura < altura_max
        distancia_min <= distancia horizontal <= distancia_max (5 m)
     La tolerancia crece con la distancia porque un error pequeno de
     inclinacion hace que el piso lejano "suba" (1 grado a 5 m = 8.7 cm).
  3. Los pixeles de obstaculo se agrupan (componentes conexas) y se descartan
     los grupos pequenos (ruido / "flying pixels" de la RealSense).

Coordenadas
-----------
Marco optico de la camara: x a la derecha, y hacia abajo, z hacia adelante.
Para un pixel (u, v) con profundidad z (metros):
    P = z * ((u - cx) / fx, (v - cy) / fy, 1)
Plano del piso: altura(P) = altura_camara + arriba . P   (arriba = normal unitaria)
"""

# ============================================================================
# GUIA RAPIDA DEL ARCHIVO
# ----------------------------------------------------------------------------
# Este archivo NO usa ROS: solo matematicas con numpy/OpenCV. Recibe una imagen
# de profundidad (cada pixel = distancia en mm) y responde "hay obstaculo? a
# cuantos metros? a que lado?". Quien lo usa es obstacle_detection_node.py, que:
#   - recibe /camera/depth/image y /camera/depth/camera_info,
#   - llama a DetectorObstaculos.procesar() con cada frame,
#   - confirma el obstaculo durante varios frames (para que no "parpadee"),
#   - publica /obstaculo/detectado, /obstaculo/distancia, /obstaculo/posicion.
# Este archivo NO frena el robot: solo detecta. Frenar lo tiene que hacer otro
# nodo que lea /obstaculo/* (p. ej. pid_message_node_nuevo.py).
#
# Partes del archivo (en orden):
#   1. paso_para()            -> cuantos pixeles saltarse (para ir mas rapido).
#   2. Calibracion            -> "donde esta el piso" respecto a la camara.
#   3. Intrinsecos            -> parametros de la lente (para pasar pixel -> 3D).
#   4. rayos(), puntos_3d()   -> pasar pixeles a puntos 3D.
#   5. ajustar_plano_piso()   -> encontrar el plano del piso en una nube de puntos.
#   6. Calibrador             -> junta varios frames y calcula una Calibracion.
#   7. DetectorObstaculos     -> la deteccion en si (se usa en cada frame).
#
# Idea en una frase: si sabemos donde esta el piso, cualquier punto que este
# MAS ALTO que el piso (entre 10 cm y 1.8 m) es un obstaculo.
# ============================================================================

import json      # para guardar/cargar la calibracion en un archivo
import math
import os

import cv2       # solo se usa para agrupar pixeles (connectedComponentsWithStats)
import numpy as np


# Error propio para cuando la calibracion sale mal (piso no visible, objetos delante,
# altura absurda...). El nodo lo atrapa y sigue usando la calibracion anterior.
class ErrorCalibracion(RuntimeError):
    pass


def paso_para(ancho, paso_640):
    """
    Paso de muestreo para una imagen de 'ancho' px, equivalente a 'paso_640' en una
    de 640 px. Asi los parametros valen igual con la profundidad reducida (212x120).
    """
    # "paso" = usar 1 de cada N pixeles (en filas y columnas). Los parametros estan
    # pensados para una imagen de 640 px de ancho; si la imagen es mas chica se
    # reduce el paso en proporcion. Ej: paso_640=4 con ancho 212 -> 4*212/640 = 1.3
    # -> 1 (se usan todos los pixeles, porque la imagen ya viene reducida).
    # Nunca menos de 1.
    return max(1, int(round(paso_640 * ancho / 640.0)))


# ================================================================ calibracion
class Calibracion:
    """Plano del piso visto desde la camara."""

    # Guarda DONDE ESTA EL PISO visto desde la camara, con 2 datos:
    #   - arriba: vector unitario (3 numeros) que apunta "hacia arriba" (perpendicular
    #             al piso), escrito en las coordenadas de la camara
    #             (x derecha, y abajo, z adelante). Si la camara esta derecha y sin
    #             inclinar, arriba = (0, -1, 0) (arriba es -y porque y apunta abajo).
    #   - altura: a cuantos metros del piso esta la camara (~0.25 m).
    # Con eso, la altura sobre el piso de cualquier punto P (en metros, coordenadas
    # de camara) es:   altura(P) = self.altura + arriba . P
    # (un punto en el piso da 0, uno en la camara da self.altura).

    def __init__(self, arriba, altura, origen="manual", info=None):
        a = np.asarray(arriba, dtype=np.float64)
        self.arriba = a / np.linalg.norm(a)      # se normaliza (largo 1) por si acaso
        self.altura = float(altura)
        self.origen = origen                     # "manual", "automatica" o "archivo" (solo informativo)
        self.info = dict(info or {})             # datos extra de la calibracion (frames usados, etc.)
        # Ejes horizontales (sobre el piso): adelante = eje optico proyectado al piso
        # La camara mira un poco hacia abajo, asi que su eje z no es horizontal.
        # Se le quita la parte que va "hacia arriba" y queda la direccion adelante paralela al piso.
        # 'derecha' es perpendicular a adelante y a arriba.
        # Con estos 3 ejes (arriba, adelante, derecha) se mide cada punto en coordenadas "del robot":
        # altura, distancia hacia adelante y desplazamiento lateral.
        z = np.array([0.0, 0.0, 1.0])
        f = z - z.dot(self.arriba) * self.arriba
        self.adelante = f / np.linalg.norm(f)
        self.derecha = np.cross(self.adelante, self.arriba)

    @classmethod
    def desde_angulos(cls, altura_m, inclinacion_deg=0.0, roll_deg=0.0):
        """Calibracion manual: camara a 'altura_m', inclinada hacia abajo 'inclinacion_deg'."""
        # Se usa cuando no hay archivo de calibracion: se mide a mano la altura de la camara y cuanto esta inclinada
        # (parametros altura_camara_m e inclinacion_deg del nodo) y se construye el vector 'arriba' a partir de esos angulos.
        p, r = math.radians(inclinacion_deg), math.radians(roll_deg)
        arriba = np.array([0.0, -math.cos(p), -math.sin(p)])
        # roll = camara girada hacia un lado (rotacion alrededor del eje z)
        rot_z = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
        return cls(rot_z @ arriba, altura_m, origen="manual")

    @property
    def inclinacion_deg(self):
        """> 0: la camara mira hacia abajo."""
        # Se recupera el angulo a partir del vector 'arriba' (solo para mostrar/guardar).
        return math.degrees(math.asin(float(np.clip(-self.arriba[2], -1, 1))))

    @property
    def roll_deg(self):
        # Cuanto esta "ladeada" la camara (deberia ser ~0).
        return math.degrees(math.atan2(self.arriba[0], -self.arriba[1]))

    # --- Guardar / cargar la calibracion en JSON (~/.ros/calibracion_obstaculos.json)
    # Asi se calibra una vez y en los siguientes arranques se carga sola.
    def a_dict(self):
        return {"arriba": [float(x) for x in self.arriba], "altura_m": self.altura,
                "inclinacion_deg": self.inclinacion_deg, "roll_deg": self.roll_deg,
                "origen": self.origen, "info": self.info}

    @classmethod
    def desde_dict(cls, d):
        return cls(d["arriba"], d["altura_m"], d.get("origen", "archivo"), d.get("info"))

    def guardar(self, ruta):
        ruta = os.path.expanduser(ruta)                         # "~" -> /home/usuario
        os.makedirs(os.path.dirname(ruta) or ".", exist_ok=True)  # crea la carpeta si no existe
        with open(ruta, "w") as f:
            json.dump(self.a_dict(), f, indent=2)

    @classmethod
    def cargar(cls, ruta):
        with open(os.path.expanduser(ruta)) as f:
            return cls.desde_dict(json.load(f))

    # Texto que aparece al imprimir la calibracion en el log del nodo
    def __repr__(self):
        return (f"Calibracion(altura={self.altura:.3f} m, inclinacion={self.inclinacion_deg:+.2f} deg, "
                f"roll={self.roll_deg:+.2f} deg, origen={self.origen})")


class Intrinsecos:
    # "Intrinsecos" = parametros de la lente, necesarios para saber hacia donde apunta cada pixel:
    #   fx, fy: distancia focal en pixeles (que tan "zoom" es la camara)
    #   cx, cy: centro optico de la imagen en pixeles (~ el centro de la imagen)
    #   ancho, alto: tamano de la imagen para la que valen estos numeros
    # Los valores reales los manda realsense_node por /camera/depth/camera_info.

    # D435, profundidad 640x480 (valores tipicos; el nodo usa los reales de /camera_info)
    FX_640, FY_640 = 385.0, 385.0

    def __init__(self, fx, fy, cx, cy, ancho, alto):
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.ancho, self.alto = int(ancho), int(alto)

    @classmethod
    def por_defecto(cls, ancho, alto, fx_640=FX_640, fy_640=FY_640):
        # Valores aproximados si todavia no llego camera_info (centro = mitad de la imagen)
        s = ancho / 640.0
        return cls(fx_640 * s, fy_640 * s, (ancho - 1) / 2.0, (alto - 1) / 2.0, ancho, alto)

    def escalar_a(self, ancho, alto):
        # Si la imagen tiene otro tamano que el de los intrinsecos, se escalan en proporcion (una imagen la mitad de ancha tiene fx y cx a la mitad).
        if (ancho, alto) == (self.ancho, self.alto):
            return self
        sx, sy = ancho / self.ancho, alto / self.alto
        return Intrinsecos(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, ancho, alto)

    def clave(self):
        # Tupla que identifica estos intrinsecos (sirve para saber si cambiaron y hay que recalcular el cache del detector).
        return (self.fx, self.fy, self.cx, self.cy, self.ancho, self.alto)


def rayos(intr, paso):
    """Direcciones (x/z, y/z) de los pixeles muestreados cada 'paso'."""
    # Para cada pixel (u, v) se calcula hacia donde "mira": un punto a 1 m de profundidad en ese pixel esta en x = (u - cx)/fx, y = (v - cy)/fy.
    # Multiplicando por la profundidad z del pixel se obtiene el punto 3D real:
    #   P = (rx * z, ry * z, z)
    # rx y ry son matrices del mismo tamano que la imagen (ya reducida por 'paso').
    # Esto depende solo de la camara, asi que se calcula una vez y se reutiliza.
    us = np.arange(0, intr.ancho, paso, dtype=np.float32)   # columnas usadas
    vs = np.arange(0, intr.alto, paso, dtype=np.float32)    # filas usadas
    rx = ((us - intr.cx) / intr.fx)[None, :].repeat(len(vs), 0)
    ry = ((vs - intr.cy) / intr.fy)[:, None].repeat(len(us), 1)
    return rx, ry


def puntos_3d(prof_m, intr, paso, fila_inicio=0.0, z_max=None):
    """Nube de puntos (N x 3, metros) de los pixeles validos."""
    # Convierte la imagen de profundidad (en metros) en una lista de puntos 3D
    # (una fila por punto: x, y, z). Solo se usa para la CALIBRACION.
    #   fila_inicio: fraccion de la imagen (desde arriba) que se ignora. Con 0.5 se
    #                usa solo la mitad de abajo, que es donde se ve el piso.
    #   z_max: se ignoran puntos mas lejos que esto (la profundidad lejana tiene mas ruido).
    rx, ry = rayos(intr, paso)
    z = prof_m[::paso, ::paso]
    validos = z > 0                       # 0 = la RealSense no pudo medir ese pixel
    if fila_inicio > 0:
        validos[: int(z.shape[0] * fila_inicio)] = False
    if z_max is not None:
        validos &= z <= z_max
    zz = z[validos]
    return np.stack([rx[validos] * zz, ry[validos] * zz, zz], axis=1).astype(np.float64)


def ajustar_plano_piso(puntos, umbral_m=0.02, iteraciones=300, angulo_max_deg=45.0,
                       semilla=0):
    """
    RANSAC de un plano "horizontal" (normal a menos de angulo_max_deg de -y de la
    camara) + refinamiento por minimos cuadrados.
    Retorna (arriba, altura, fraccion_inliers).
    """
    # Encuentra el plano del PISO en una nube de puntos aunque haya otras cosas
    # (una pared, una piedra...). Metodo RANSAC:
    #   1. Se eligen 3 puntos al azar y se calcula el plano que pasa por ellos.
    #   2. Se cuenta cuantos puntos quedan a menos de 'umbral_m' (2 cm) de ese plano ("votos").
    #   3. Se repite 'iteraciones' veces y gana el plano con mas votos.
    #   4. Se afina el ganador con todos sus puntos (minimos cuadrados, via SVD).
    # Retorna: arriba (normal del piso), altura de la camara y que fraccion de los
    # puntos esta en el piso (si es baja, habia muchos objetos delante).
    n_pts = len(puntos)
    if n_pts < 100:
        raise ErrorCalibracion(f"Muy pocos puntos de piso validos ({n_pts}). "
                               "Revisa que la camara vea el suelo.")
    rng = np.random.default_rng(semilla)   # generador de numeros al azar (con semilla = repetible)
    # Para contar votos rapido se usa una muestra de hasta 1500 puntos, no todos
    muestra = puntos[rng.choice(n_pts, min(n_pts, 1500), replace=False)]

    # Se prueban todos los planos candidatos A LA VEZ (con matrices, sin for):
    # cada fila de idx son los indices de 3 puntos al azar.
    idx = rng.integers(0, n_pts, (iteraciones, 3))
    p1, p2, p3 = puntos[idx[:, 0]], puntos[idx[:, 1]], puntos[idx[:, 2]]
    # La normal del plano por 3 puntos es el producto cruz de dos de sus lados
    normales = np.cross(p2 - p1, p3 - p1)
    largo = np.linalg.norm(normales, axis=1)
    ok = largo > 1e-9                                        # descarta 3 puntos en linea recta
    normales, p1 = normales[ok] / largo[ok, None], p1[ok]
    normales[normales[:, 1] > 0] *= -1                       # "arriba" = hacia -y
    # Solo se aceptan planos "casi horizontales" (inclinados menos de 45 grados).
    # Asi una pared nunca se confunde con el piso.
    ok = -normales[:, 1] >= math.cos(math.radians(angulo_max_deg))
    normales, p1 = normales[ok], p1[ok]
    d = -np.einsum("ij,ij->i", normales, p1)                 # altura de la camara
    ok = d > 0                                               # el piso tiene que estar DEBAJO de la camara
    normales, d = normales[ok], d[ok]
    if len(normales) == 0:
        raise ErrorCalibracion("No se encontro ningun plano horizontal bajo la camara.")

    # Votos: para cada plano candidato, cuantos puntos de la muestra estan a < umbral_m
    # (distancia de un punto P al plano = |normal . P + d|)
    votos = (np.abs(muestra @ normales.T + d) < umbral_m).sum(axis=0)
    mejor = int(np.argmax(votos))
    n, h = normales[mejor], d[mejor]

    # Refinamiento con todos los inliers (2 pasadas)
    # "inliers" = puntos que estan en el plano. Se ajusta el plano que mejor pasa por todos ellos:
    # la normal es la direccion en que los puntos varian MENOS (ultimo vector de la SVD).
    # Se hace 2 veces porque al mejorar el plano cambian los inliers.
    for _ in range(2):
        inl = puntos[np.abs(puntos @ n + h) < umbral_m]
        c = inl.mean(axis=0)                                 # centro de los puntos del piso
        _, _, vt = np.linalg.svd(inl - c, full_matrices=False)
        n = vt[-1] if vt[-1][1] < 0 else -vt[-1]             # que la normal apunte hacia arriba (-y)
        h = -float(n @ c)
    # Fraccion de TODOS los puntos que quedaron en el piso
    fraccion = float(np.mean(np.abs(puntos @ n + h) < umbral_m))
    return n, h, fraccion


class Calibrador:
    """
    Junta 'n_frames' frames de profundidad del piso despejado y estima el plano.
      cal = Calibrador(n_frames=15)
      for prof in frames: res = cal.agregar(prof, intr)   # None hasta terminar
    Al terminar retorna una Calibracion o lanza ErrorCalibracion.
    """

    # Se crea cuando se llama al servicio /obstaculos/calibrar. El nodo le pasa los
    # siguientes 'n_frames' frames con agregar(); en cada uno se busca el piso, y al
    # final se toma la MEDIANA de todos (asi un frame malo no arruina el resultado).
    # IMPORTANTE: al calibrar, delante del robot tiene que haber piso despejado.
    #
    # Parametros:
    #   n_frames          cuantos frames se juntan
    #   altura_esperada   altura real aproximada de la camara (m). Si el resultado se
    #   tolerancia_altura aleja mas que la tolerancia, se rechaza (se encontro otra cosa).
    #   fila_inicio       solo se usa la parte de abajo de la imagen (0.5 = mitad de abajo)
    #   distancia_max     se ignoran puntos mas lejos que esto (m)
    #   fraccion_min      minimo de puntos que deben ser piso (0.5 = 50%) para aceptar el frame
    #   umbral_m          distancia maxima al plano para contar como piso (2 cm)
    #   escala_profundidad  la RealSense da mm -> 0.001 para pasar a metros
    #   paso_640          ver paso_para()
    #   iteraciones       intentos de RANSAC por frame (mas = mas seguro, mas lento)

    def __init__(self, n_frames=15, altura_esperada=0.25, tolerancia_altura=0.15,
                 fila_inicio=0.5, distancia_max=4.0, fraccion_min=0.5, umbral_m=0.02,
                 escala_profundidad=0.001, paso_640=4, iteraciones=150):
        self.n_frames = max(1, int(n_frames))
        self.altura_esperada = altura_esperada
        self.tolerancia_altura = tolerancia_altura
        self.fila_inicio, self.distancia_max = fila_inicio, distancia_max
        self.fraccion_min, self.umbral_m = fraccion_min, umbral_m
        self.escala, self.paso_640 = escala_profundidad, paso_640
        self.iteraciones = iteraciones
        self.resultados = []    # (normal, altura, fraccion) de cada frame que salio bien
        self.errores = []       # mensajes de los frames que salieron mal
        self.vistos = 0         # frames recibidos hasta ahora

    @property
    def terminado(self):
        return self.vistos >= self.n_frames

    def agregar(self, prof, intr):
        # Procesa UN frame. Retorna None mientras faltan frames; con el ultimo retorna
        # la Calibracion final (o lanza ErrorCalibracion si fallo).
        prof_m = prof.astype(np.float32) * self.escala      # mm -> metros
        self.vistos += 1
        try:
            paso = paso_para(prof.shape[1], self.paso_640)
            pts = puntos_3d(prof_m, intr, paso, self.fila_inicio, self.distancia_max)
            n, h, frac = ajustar_plano_piso(pts, self.umbral_m, self.iteraciones, semilla=self.vistos)
            if frac < self.fraccion_min:
                raise ErrorCalibracion(
                    f"solo {100 * frac:.0f}% de la parte baja de la imagen es piso plano "
                    "(hay objetos delante?)")
            self.resultados.append((n, h, frac))
        except ErrorCalibracion as e:
            # Un frame malo no detiene la calibracion: se anota y se sigue
            self.errores.append(str(e))
        if self.terminado:
            return self.resultado()
        return None

    def resultado(self):
        # Combina los frames buenos. Se exige que al menos la MITAD haya salido bien.
        if len(self.resultados) < max(1, self.n_frames // 2):
            motivo = self.errores[-1] if self.errores else "sin frames"
            raise ErrorCalibracion(
                f"Calibracion fallida: {len(self.resultados)}/{self.vistos} frames validos ({motivo})")
        normales = np.array([r[0] for r in self.resultados])
        alturas = np.array([r[1] for r in self.resultados])
        # Mediana (y no promedio) para que un frame raro no mueva el resultado
        arriba = np.median(normales, axis=0)
        altura = float(np.median(alturas))
        # Control de cordura: si la altura encontrada no se parece a la real, el plano
        # probablemente no era el piso (ej. una mesa o una caja grande delante).
        if self.tolerancia_altura and abs(altura - self.altura_esperada) > self.tolerancia_altura:
            raise ErrorCalibracion(
                f"Altura estimada {altura:.3f} m muy distinta de la esperada "
                f"{self.altura_esperada:.2f} m: el plano encontrado no parece ser el piso.")
        # Datos para revisar la calidad de la calibracion (se guardan en el JSON)
        info = {"frames": self.vistos, "frames_validos": len(self.resultados),
                "dispersion_altura_m": float(alturas.std()),   # chica = calibracion estable
                "fraccion_piso": float(np.mean([r[2] for r in self.resultados]))}
        return Calibracion(arriba, altura, origen="automatica", info=info)


# DETECCIÓN -------------------------------------------------------------
class DetectorObstaculos:
    # Es la parte que corre en CADA frame. Para cada pixel calcula:
    #   altura   = cuanto sobre el piso esta ese punto (m)
    #   adelante = distancia hacia adelante, medida sobre el piso (m)
    #   lateral  = desplazamiento hacia la derecha (+) o izquierda (-) (m)
    # y marca como obstaculo los pixeles que cumplen todas las condiciones:
    #   - distancia entre distancia_min (0.3 m) y distancia_max (5 m)
    #   - altura entre altura_min (+ tolerancia que crece con la distancia) y altura_max
    #   - (opcional) |lateral| <= ancho_corredor / 2: solo lo que esta en el camino
    # Despues junta los pixeles marcados en grupos y cada grupo grande es un obstaculo.
    #
    # Parametros:
    #   calibracion           donde esta el piso (Calibracion)
    #   distancia_max/min     rango de distancias que se revisan (m)
    #   altura_min            menos alto que esto se considera piso (10 cm: pasto, desniveles)
    #   altura_max            mas alto que esto no choca (ramas, techos)
    #   tolerancia_por_metro  se suma a altura_min por cada metro de distancia (el piso lejano "parece" mas alto por pequenos errores de calibracion)
    #   ancho_corredor        0 = todo lo que ve la camara; > 0 = solo una franja de ese ancho (m) delante del robot.
    #                         Util para no frenar por cosas al costado de la pista.
    #   paso_640              se usa 1 de cada N pixeles, con N medido en una imagen de 640 px de ancho
    #                         (con la profundidad de 212 px de ancho, paso_640=4 -> 1 de cada 1).
    #   area_min_640          area minima de un obstaculo en px de una imagen de 640 de ancho (128 px ~ caja de 30 cm a 5 m).
    #                         Grupos mas chicos se ignoran (ruido).
    #   escala_profundidad    0.001: la RealSense entrega mm
    def __init__(self, calibracion, distancia_max=5.0, distancia_min=0.3, altura_min=0.10,
                 altura_max=1.8, tolerancia_por_metro=0.02, ancho_corredor=1.5, paso_640=4,
                 area_min_640=128.0, escala_profundidad=0.001):
        """
        paso_640: 
        area_min_640: 
        """
        self._cache = None
        self.calibracion = calibracion
        self.distancia_max, self.distancia_min = distancia_max, distancia_min
        self.altura_min, self.altura_max = altura_min, altura_max
        self.tol_m = tolerancia_por_metro
        self.ancho_corredor = ancho_corredor
        self.paso_640 = paso_640
        self.area_min_640 = area_min_640
        self.escala = escala_profundidad
        self._cache = None  # (clave, ru, rf, rr)

    # 'calibracion' es una "propiedad": al asignar una calibracion nueva (por ejemplo despues de llamar a /obstaculos/calibrar) se borra el cache automaticamente.
    @property
    def calibracion(self):
        return self._calibracion

    @calibracion.setter
    def calibracion(self, cal):
        self._calibracion = cal
        self._cache = None  # los rayos dependen del plano del piso

    def _rayos(self, intr, paso):
        # TRUCO para ir rapido en la Raspberry: para cada pixel se precalcula
        #   ru = cuanto SUBE el punto por cada metro de profundidad
        #   rf = cuanto AVANZA el punto por cada metro de profundidad
        #   rr = cuanto se va a la DERECHA por cada metro de profundidad
        # Despues, en cada frame basta con multiplicar por la profundidad z:
        #   altura = altura_camara + z * ru,  adelante = z * rf,  lateral = z * rr
        # Estas matrices solo dependen de la camara y de la calibracion, asi que se guardan (cache) y solo se recalculan si cambia alguna de las dos.
        cal = self.calibracion
        clave = (intr.clave(), paso)
        if self._cache is None or self._cache[0] != clave:
            rx, ry = rayos(intr, paso)
            # productos punto de cada rayo (x/z, y/z, 1) con los ejes del piso
            ru = cal.arriba[0] * rx + cal.arriba[1] * ry + cal.arriba[2]
            rf = cal.adelante[0] * rx + cal.adelante[1] * ry + cal.adelante[2]
            rr = cal.derecha[0] * rx + cal.derecha[1] * ry + cal.derecha[2]
            self._cache = (clave, ru, rf, rr)
        return self._cache[1:]

    def procesar(self, prof, intr):
        """
        prof: imagen de profundidad (uint16 en mm de la RealSense, o float en metros
              con escala_profundidad=1). intr: Intrinsecos.
        Retorna dict con hay_obstaculo, distancia (m), adelante, lateral (+ = derecha),
        altura (m sobre el piso), obstaculos (lista, del mas cercano al mas lejano)
        y mascara (uint8, resolucion reducida por 'paso').
        """
        # ---- 1. Preparar: intrinsecos al tamano de esta imagen, paso y profundidad en m
        intr = intr.escalar_a(prof.shape[1], prof.shape[0])
        paso = paso_para(prof.shape[1], self.paso_640)
        ru, rf, rr = self._rayos(intr, paso)
        z = prof[::paso, ::paso].astype(np.float32) * self.escala

        # ---- 2. Altura sobre el piso y distancia hacia adelante de cada pixel
        altura = self.calibracion.altura + z * ru
        adelante = z * rf
        # Filtro barato primero: con distancia > max, punto sin dato o bajo el umbral
        # de altura (la mayoria de la imagen es piso) no se calcula nada mas.
        # 'm' es una mascara True/False del tamano de la imagen: True = posible obstaculo.
        m = (z > 0) & (adelante > 0) & (adelante <= self.distancia_max)
        m &= (altura > self.altura_min) & (altura < self.altura_max)
        # ---- 3. Desplazamiento lateral y distancia real (en el plano del piso)
        lateral = z * rr
        dist = np.hypot(adelante, lateral)          # sqrt(adelante^2 + lateral^2)
        m &= (dist >= self.distancia_min) & (dist <= self.distancia_max)
        # altura minima que crece con la distancia (ver tolerancia_por_metro)
        m &= altura > self.altura_min + self.tol_m * dist
        if self.ancho_corredor > 0:
            # solo lo que esta dentro de la franja delante del robot
            m &= np.abs(lateral) <= self.ancho_corredor / 2.0
        mascara = m.astype(np.uint8)                # 1 = pixel de obstaculo, 0 = no
        obstaculos = []
        if not mascara.any():
            # ningun pixel cumple: no hay obstaculo (salida rapida, el caso mas comun)
            return {"hay_obstaculo": False, "obstaculos": obstaculos, "mascara": mascara}

        # ---- 4. Agrupar pixeles vecinos en "manchas" y borrar las chicas (ruido)
        # min_celdas = area minima de una mancha, pasada de "px de una imagen de 640"
        # a celdas de esta imagen (que puede ser mas chica o estar muestreada con paso).
        celda_640 = paso * 640.0 / prof.shape[1]          # tamano de una celda en px de 640
        min_celdas = max(2, int(round(self.area_min_640 / celda_640 ** 2)))
        # connectedComponentsWithStats numera cada mancha (etiquetas: 0 = fondo,
        # 1..n-1 = manchas) y da su caja (x, y, ancho, alto) y su area en 'stats'.
        n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)
        grandes = stats[:, cv2.CC_STAT_AREA] >= min_celdas
        grandes[0] = False                                 # 0 = fondo
        mascara = grandes[etiquetas].astype(np.uint8)      # borra el ruido de una vez
        # ---- 5. Para cada mancha grande (= un obstaculo) se calculan sus datos
        for i in np.nonzero(grandes)[0]:
            area = int(stats[i, cv2.CC_STAT_AREA])
            sel = etiquetas == i                    # pixeles de este obstaculo
            d = dist[sel]
            # Distancia = percentil 10 (la parte mas cercana del obstaculo), en vez del
            # minimo, para que un pixel suelto con mala medicion no la arruine.
            d_cerca = float(np.percentile(d, 10))   # robusto a pixeles sueltos
            cerca = d <= d_cerca + 0.05             # pixeles de la "cara" cercana (5 cm)
            x, y, w, h = (int(v) * paso for v in stats[i, :4])   # caja en px de la imagen recibida
            obstaculos.append({
                "distancia": d_cerca,                                   # m (en el piso)
                "adelante": float(np.median(adelante[sel][cerca])),    # m hacia adelante
                "lateral": float(np.median(lateral[sel][cerca])),      # m, + = derecha
                "altura": float(np.percentile(altura[sel], 95)),       # m, alto del obstaculo
                "celdas": area,                                         # tamano de la mancha
                "caja_px": (x, y, w, h),                                # para dibujarlo
            })
        obstaculos.sort(key=lambda o: o["distancia"])     # el mas cercano primero

        # ---- 6. Resultado. Arriba del dict se copian los datos del obstaculo MAS CERCANO,
        # que es lo que publica el nodo en /obstaculo/distancia y /obstaculo/posicion.
        res = {"hay_obstaculo": bool(obstaculos), "obstaculos": obstaculos, "mascara": mascara}
        if obstaculos:
            res.update({k: obstaculos[0][k] for k in ("distancia", "adelante", "lateral", "altura")})
        return res
