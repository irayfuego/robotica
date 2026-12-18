#!/usr/bin/env python3
"""
voice_command_node.py -- comandos de voz en lenguaje natural, siempre activo.

El microfono esta en la HuskyLens 2 y su PCM de captura lo tiene tomado el
firmware (/opt/menu), asi que NO se puede usar arecord directo. La captura se
hace por el MCP server de la HuskyLens (start_recording_audio), igual que la
reproduccion del TTS. El reconocimiento es offline con Vosk (sin internet, sin
enviar audio a la nube).

Flujo (escucha continua):
  1. Bucle: start_recording_audio(duration=W) en la HuskyLens, alternando dos
     slots para que la escucha sea casi continua.
  2. Por cada ventana grabada: scp del MP3 al Pi -> sox a WAV 16k mono.
  3. VAD por energia RMS: descarta ventanas en silencio (ahorra CPU de STT).
  4. Vosk transcribe el WAV a texto.
  5. NLU hibrido (ver _dispatch): sin wake-word, solo reglas locales (gratis);
     con wake-word ('robot'), la instruccion se manda a Gemini para lenguaje
     natural. Asi solo las frases dirigidas al robot consumen cuota del LLM.

Para que el robot no se oiga a si mismo, se silencia (no graba ni procesa)
mientras suena el TTS: escucha /robot/say y se auto-mutea un tiempo estimado.

Subscriptions:
  /robot/say  (std_msgs/String)  -- para auto-mute mientras el robot habla

Publications:
  /robot/voice_raw     (std_msgs/String)  -- transcripcion cruda de Vosk
  /robot_eyes/emotion  (std_msgs/String)  -- emocion derivada del comando
  /robot_eyes/behavior (std_msgs/String)  -- comportamiento derivado del comando
  /robot/say           (std_msgs/String)  -- respuesta hablada del robot

Parameters (ver robot_eyes_params.yaml, seccion voice_command_node).
  gemini_api_key  clave API de Gemini; si vacia, usa variable GEMINI_API_KEY.
                  Preferir variable de entorno: no ponerla en el YAML (es publico).
"""

import base64
import datetime
import json
import os
import queue
import re
import subprocess
import threading
import time
import unicodedata
import urllib.error
import urllib.request

try:
    import audioop                       # stdlib (Python <= 3.12); resample/mono
    HAS_AUDIOOP = True
except ImportError:
    HAS_AUDIOOP = False
import wave

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from std_msgs.msg import String
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    print('[WARN] rclpy not found -- voice_command_node needs ROS to run.')

try:
    from vosk import Model, KaldiRecognizer
    HAS_VOSK = True
except ImportError:
    HAS_VOSK = False

# Reutiliza el cliente MCP HTTP+SSE del nodo de TTS (mismo servidor, puerto 3000)
from .huskylens_tts_node import McpSseClient
from .mission_voice import MissionVoice


# --------------------------------------------------------------------------- #
#  NLU por palabras clave (fallback cuando Gemini no esta configurado o falla) #
# --------------------------------------------------------------------------- #
# Se evaluan EN ORDEN y gana la primera que casa: las claves mas especificas
# ('parpadea dos veces', 'mira a la izquierda') van ANTES que las genericas
# ('parpadea', 'mira alrededor'). Claves sin tildes (el texto se normaliza).
# Como transcribe Vosk-es «furbi» en la practica (prueba real 2026-12-16:
# «quite la voz de four vi», «quita la voz de surubi»).
_FURBI = ('furbi', 'furby', 'four vi', 'four bi', 'fur vi', 'sur vi', 'furvi', 'surubi')

DEFAULT_RULES = [
    # ---- modo de voz (antes que nada para que no case con otra regla) -------
    # «quita/quite/quitame/apaga… la voz de <lo que sea>» vuelve a la voz
    # normal aunque Vosk destroce «furbi»: la unica voz especial es Furbi.
    {'keys': ['habla normal', 'voz normal', 'tu voz normal', 'voz de robot'] + [
        f'{verbo} la voz de'
        for verbo in ('quita', 'quite', 'quitar', 'quitame', 'quitale', 'desactiva',
                      'apaga', 'no uses', 'no pongas')
    ] + [
        f'{orden} {mascota}'
        for orden in ('quita el', 'quite el', 'quita voz de', 'quita el modo', 'quite el modo',
                      'desactiva el modo', 'apaga el modo', 'deja de hablar como',
                      'deja de hablar como un', 'no hables como', 'no hables como un')
        for mascota in _FURBI
    ], 'voice_mode': 'normal', 'emotion': 'happy',
     'say': 'Vale, vuelvo a mi voz de siempre.'},
    # Las desactivaciones completas de arriba tienen prioridad sobre «furbi».
    # Variantes foneticas de Vosk y un par de disparadores en espanol fiables
    # ("voz de juguete", "voz aguda").
    {'keys': ['voz de furbi', 'modo furbi', 'habla como un furbi', 'como un furbi',
              'voz de furby', 'voz de juguete', 'voz aguda'] + list(_FURBI),
     'voice_mode': 'furby', 'emotion': 'happy', 'say': 'Vale! Hablo como un Furbi!'},

    # ---- utilidades del sistema (offline; 'action' ejecuta logica) ---------
    {'keys': ['que hora es', 'dime la hora', 'la hora que es', 'que hora'],
     'action': 'say_time'},
    {'keys': ['que dia es', 'que fecha es', 'el dia de hoy', 'que fecha', 'que dia'],
     'action': 'say_date'},
    {'keys': ['cuenta atras', 'cuenta hasta diez', 'haz una cuenta atras'],
     'action': 'countdown'},

    # ---- control del propio robot (offline; 'action') ----------------------
    {'keys': ['callate', 'silencio', 'calla', 'para de hablar', 'cierra la boca'],
     'action': 'tts_stop'},
    {'keys': ['repite', 'otra vez', 'que has dicho', 'repitelo'],
     'action': 'tts_repeat'},
    {'keys': ['mas alto', 'mas fuerte', 'sube el volumen', 'habla mas alto'],
     'action': 'vol_up'},
    {'keys': ['mas bajo', 'mas bajito', 'baja el volumen', 'habla mas bajo'],
     'action': 'vol_down'},

    # ---- control de la mirada por camara (seguir caras / descansar) --------
    {'keys': ['sigueme con la mirada', 'sigue mi cara', 'mira a la gente',
              'fijate en mi', 'vuelve a mirarme', 'mira a las personas',
              'sigue las caras', 'mira a mi cara'],
     'action': 'gaze_follow', 'say': 'Vale, te sigo con la mirada.'},
    {'keys': ['deja de mirarme', 'deja de seguirme', 'descansa la mirada',
              'no me mires', 'no me sigas', 'deja de seguir caras',
              'relaja la mirada'],
     'action': 'gaze_rest', 'say': 'Vale, descanso la mirada.'},

    # ---- reacciones expresivas ---------------------------------------------
    {'keys': ['asustate', 'que susto', 'da un susto'],
     'emotion': 'surprised', 'say': 'Ah!'},
    {'keys': ['riete', 'jajaja', 'una risa', 'haz una risa'],
     'emotion': 'happy', 'say': 'Ja, ja, ja!'},
    {'keys': ['haz el tonto', 'haz una tonteria', 'una tonteria', 'haz el ridiculo'],
     'behavior': 'dizzy', 'say': 'Bla bla bla, soy un robot tontorron!'},
    {'keys': ['finge que duermes', 'haz como que duermes', 'ronca', 'hazte el dormido'],
     'emotion': 'sleeping', 'say': 'Zzz... zzz...'},

    # ---- dormir / despertar (antes que 'hola': 'buenos dias' despierta) ----
    {'keys': ['despierta', 'despiertate', 'levantate', 'buenos dias'],
     'emotion': 'neutral', 'behavior': 'wake_up', 'say': 'Buenos dias!'},
    {'keys': ['duermete', 'a dormir', 'buenas noches', 'duerme', 've a dormir'],
     'emotion': 'sleeping', 'say': 'Buenas noches.'},

    # ---- emociones ---------------------------------------------------------
    {'keys': ['ponte triste', 'estas triste', 'pon cara triste', 'triste',
              'tristeza', 'pena'],
     'emotion': 'sad'},
    {'keys': ['enfadado', 'enojado', 'enfadate', 'enojate', 'rabia', 'enfado',
              'furioso'],
     'emotion': 'angry'},
    {'keys': ['sorprendido', 'sorpresa', 'asombrado', 'asombro'],
     'emotion': 'surprised'},
    {'keys': ['confundido', 'confuso', 'confusion', 'no entiendo'],
     'emotion': 'confused'},
    {'keys': ['sospecha', 'sospechoso', 'desconfia', 'desconfianza'],
     'emotion': 'suspicious'},
    {'keys': ['cansado', 'sueno', 'agotado', 'fatiga', 'aburrido'],
     'emotion': 'tired'},
    {'keys': ['te quiero', 'enamorado', 'corazon', 'amor', 'carino'],
     'emotion': 'love', 'say': 'Yo tambien te quiero.'},
    {'keys': ['ponte feliz', 'estas feliz', 'alegrate', 'feliz', 'contento',
              'alegre', 'sonrie', 'alegria'],
     'emotion': 'happy', 'say': 'Que alegria!'},
    {'keys': ['neutral', 'tranquilo', 'relajate', 'calma', 'normal'],
     'emotion': 'neutral'},

    # ---- efectos especiales de los ojos ------------------------------------
    {'keys': ['mareado', 'mareo', 'te mareas', 'das vueltas'],
     'behavior': 'dizzy', 'say': 'Uy, que mareo!'},
    {'keys': ['ojos en blanco'],
     'behavior': 'roll_eyes'},
    {'keys': ['dilata las pupilas', 'pupilas grandes'],
     'behavior': 'dilate'},

    # ---- parpadeos y guinos (especificos antes que genericos) --------------
    {'keys': ['parpadea dos veces', 'doble parpadeo'],
     'behavior': 'double_blink'},
    {'keys': ['parpadea despacio', 'parpadeo lento'],
     'behavior': 'slow_blink'},
    {'keys': ['parpadea', 'parpadear', 'parpadeo'],
     'behavior': 'blink'},
    {'keys': ['guina el ojo izquierdo', 'guino izquierdo'],
     'behavior': 'wink_left'},
    {'keys': ['guina', 'guino', 'guiname'],
     'behavior': 'wink_right'},

    # ---- mirada (especificos antes que 'mira alrededor') -------------------
    {'keys': ['mira a la izquierda', 'mira izquierda'],
     'behavior': 'look_left'},
    {'keys': ['mira a la derecha', 'mira derecha'],
     'behavior': 'look_right'},
    {'keys': ['mira arriba', 'mira hacia arriba'],
     'behavior': 'look_up'},
    {'keys': ['mira abajo', 'mira hacia abajo'],
     'behavior': 'look_down'},
    {'keys': ['mira al frente', 'mira al centro', 'mirame'],
     'behavior': 'look_center'},
    {'keys': ['mira alrededor', 'mira a tu alrededor', 'busca', 'explora',
              'echa un vistazo'],
     'behavior': 'look_around'},
    {'keys': ['escanea', 'escaneo', 'rastrea'],
     'behavior': 'scan'},
    {'keys': ['piensa', 'pensando', 'reflexiona'],
     'behavior': 'thinking'},
    {'keys': ['atencion', 'atento', 'alerta'],
     'behavior': 'notice'},

    # ---- social -------------------------------------------------------------
    {'keys': ['como te llamas', 'tu nombre', 'quien eres'],
     'say': 'Soy tu robot, encantado.'},
    {'keys': ['como estas', 'que tal'],
     'say': 'Estoy muy bien, gracias.'},
    {'keys': ['gracias'],
     'emotion': 'happy', 'say': 'De nada!'},
    {'keys': ['adios', 'hasta luego', 'nos vemos', 'chao'],
     'emotion': 'happy', 'say': 'Hasta luego!'},
    {'keys': ['hola', 'buenas tardes', 'saluda', 'saludo'],
     'emotion': 'happy', 'say': 'Hola! Como estas?'},
]


def normalize(text):
    # Pasa a minúsculas, pliega tildes y separa palabras por puntuación.
    text = unicodedata.normalize('NFKD', text.casefold())
    text = ''.join(char for char in text if not unicodedata.combining(char))
    return ' '.join(re.findall(r'[^\W_]+', text))


# --------------------------------------------------------------------------- #
#  Cliente Gemini (solo stdlib). Interpreta la transcripcion de voz y devuelve #
#  {emotion, intensity, behavior, say}. Opcionalmente usa Google Search para    #
#  responder preguntas del mundo real (tiempo, noticias, datos actuales).       #
# --------------------------------------------------------------------------- #
class GeminiClient:

    _URL = ('https://generativelanguage.googleapis.com/v1beta/models/'
            '%s:generateContent?key=%s')

    _BASE_SYSTEM = (
        'Eres el cerebro de un robot amigable con ojos animados. '
        'Recibes lo que el usuario acaba de decir por voz (transcripcion Vosk, '
        'puede tener errores menores) y decides como reacciona el robot. '
        'Responde UNICAMENTE con un objeto JSON (sin texto antes ni despues, '
        'sin marcas de codigo) con exactamente cuatro campos:\n'
        '- emotion: una de [neutral, happy, sad, angry, surprised, confused, '
        'suspicious, tired, love, sleeping] o cadena vacia si no cambia.\n'
        '- intensity: numero entre 0.0 y 1.0, lo intensa que es la emocion '
        '(0.3 leve, 0.6 moderada, 1.0 maxima). Usa 1.0 si dudas.\n'
        '- behavior: una de [blink, double_blink, wink_right, wink_left, '
        'look_around, look_left, look_right, look_up, look_down, look_center, '
        'scan, thinking, dizzy, roll_eyes, notice, dilate, wake_up] '
        'o cadena vacia.\n'
        '- say: lo que dira el robot EN VOZ ALTA, en espanol, BREVE (1-2 frases).\n'
        '- need_photo: true SOLO si para responder necesitas VER por la camara '
        '(te preguntan que ves, que hay delante, de que color es algo, cuantos '
        'dedos hay, quien soy, etc.); en cualquier otro caso false. Si pones '
        'need_photo true, deja "say" vacio (ya hablaras al ver la foto).\n'
        '- camera: controla la mirada/camara del robot segun lo que pida el '
        'usuario. "follow" si quiere que le sigas/mires o prestes atencion (a el '
        'o a la gente); "track" si quiere que sigas o te fijes en un OBJETO '
        'concreto que tiene delante ("sigue esta pelota", "fijate en este '
        'objeto"); "rest" si quiere que dejes de mirar o descanses; "emotion_on" '
        'para imitar su cara/emociones; "emotion_off" para dejar de imitar; '
        'cadena vacia si no aplica.'
    )

    _VISION_SYSTEM = (
        'Eres el cerebro de un robot con ojos. Te paso una FOTO de lo que la '
        'camara del robot esta viendo AHORA y lo que el usuario ha dicho. '
        'Responde UNICAMENTE con un objeto JSON (sin texto ni marcas alrededor) '
        'con: emotion, intensity, behavior, say. En "say" describe en español, '
        'de forma natural y simpatica y BREVE (1-2 frases), lo que se ve en la '
        'foto respondiendo a lo que pregunta el usuario. Si la imagen sale '
        'oscura o no se distingue nada, dilo con naturalidad. Valores de '
        'emotion/behavior como en el resto del sistema (p.ej. happy, surprised, '
        'look_around) o cadena vacia.'
    )

    _SEARCH_NOTE = (
        '\nPuedes usar la busqueda de Google SOLO cuando te pregunten por datos '
        'reales o actuales (tiempo, noticias, hechos, fechas, deportes, precios). '
        'Para conversacion normal NO busques. Si buscas, resume la respuesta en '
        '"say" en una o dos frases cortas, sin enlaces ni citas.'
    )

    _PERSONA = (
        '\nEl robot es simpatico, curioso y expresivo. Habla siempre en espanol.'
    )

    def __init__(self, api_key, model='gemini-2.5-flash-lite',
                 grounding=False, logger=None):
        self._key = api_key
        self._model = model
        self._grounding = grounding
        self._log = logger
        self._system = self._BASE_SYSTEM
        if grounding:
            self._system += self._SEARCH_NOTE
        self._system += self._PERSONA

    def _call(self, payload, timeout):
        """POST a Gemini con reintentos ante errores transitorios (503 modelo
        saturado, 429 ritmo, 500, timeouts). Devuelve el body JSON o None.
        Asi un pico puntual de Google no deja al robot sin responder."""
        data = json.dumps(payload).encode('utf-8')
        for attempt in range(3):
            req = urllib.request.Request(
                self._URL % (self._model, self._key), data=data,
                headers={'Content-Type': 'application/json'}, method='POST')
            try:
                with urllib.request.urlopen(req, timeout=timeout) as r:
                    return json.loads(r.read().decode('utf-8'))
            except urllib.error.HTTPError as e:
                code = e.code
                detail = e.read().decode('utf-8', 'replace')[:150]
                if code in (429, 500, 503) and attempt < 2:
                    time.sleep(2.0 * (attempt + 1))      # 2 s, luego 4 s
                    continue
                if self._log:
                    self._log('Gemini HTTP %d: %s' % (code, detail))
                return None
            except Exception as e:
                if attempt < 2:
                    time.sleep(1.5)
                    continue
                if self._log:
                    self._log('Gemini error: %s' % e)
                return None
        return None

    def dispatch(self, text, history=None, timeout=None):
        """Llama a Gemini y devuelve {emotion, intensity, behavior, say}, o None.
        history: turnos previos [{'role':'user'/'model','text':...}] para dar hilo
        conversacional (modo conversacion). Con grounding la busqueda web tarda
        mas (~8s), de ahi el timeout mayor."""
        if timeout is None:
            timeout = 15.0 if self._grounding else 8.0
        gen_cfg = {'temperature': 0}
        contents = []
        for turn in (history or []):
            contents.append({'role': turn['role'],
                             'parts': [{'text': turn['text']}]})
        contents.append({'role': 'user', 'parts': [{'text': text}]})
        payload = {
            'systemInstruction': {'parts': [{'text': self._system}]},
            'contents': contents,
            'generationConfig': gen_cfg,
        }
        if self._grounding:
            # google_search NO es compatible con responseSchema: pedimos el JSON
            # por el prompt y lo extraemos a mano.
            payload['tools'] = [{'google_search': {}}]
        else:
            gen_cfg['responseMimeType'] = 'application/json'
            gen_cfg['responseSchema'] = {
                'type': 'OBJECT',
                'properties': {
                    'emotion':    {'type': 'STRING'},
                    'intensity':  {'type': 'NUMBER'},
                    'behavior':   {'type': 'STRING'},
                    'say':        {'type': 'STRING'},
                    'need_photo': {'type': 'BOOLEAN'},
                    'camera':     {'type': 'STRING'},
                },
                'required': ['emotion', 'intensity', 'behavior', 'say'],
            }
        body = self._call(payload, timeout)
        return self._parse(body) if body is not None else None

    def _parse(self, body):
        """Extrae el JSON de la respuesta. Con grounding puede venir texto
        alrededor (o solo prosa): si no hay JSON, se usa el texto como 'say'."""
        try:
            parts = body['candidates'][0]['content']['parts']
            txt = ''.join(p.get('text', '') for p in parts
                          if isinstance(p, dict)).strip()
        except Exception as e:
            if self._log:
                # Sin el cuerpo: podria contener parte de la conversacion.
                self._log('Gemini sin texto: %s (respuesta de %d bytes)'
                          % (type(e).__name__, len(str(body))))
            return None
        if not txt:
            return None
        # Intentar extraer un objeto JSON del texto.
        obj = None
        if '{' in txt and '}' in txt:
            frag = txt[txt.find('{'):txt.rfind('}') + 1]
            try:
                obj = json.loads(frag)
            except Exception:
                obj = None
        if isinstance(obj, dict):
            try:
                intensity = max(0.0, min(1.0, float(obj.get('intensity', 1.0))))
            except (TypeError, ValueError):
                intensity = 1.0
            return {
                'emotion':    str(obj.get('emotion',  '')).strip(),
                'intensity':  intensity,
                'behavior':   str(obj.get('behavior', '')).strip(),
                'say':        str(obj.get('say',      '')).strip(),
                'need_photo': bool(obj.get('need_photo', False)),
                'camera':     str(obj.get('camera', '')).strip(),
            }
        # Fallback: el modelo respondio en prosa (tipico tras una busqueda).
        say = txt.replace('`', '').strip()
        return {'emotion': '', 'intensity': 1.0, 'behavior': '', 'say': say,
                'need_photo': False, 'camera': ''}

    def dispatch_vision(self, image_bytes, instruction='', history=None,
                        timeout=20.0):
        """Como dispatch pero con una FOTO (JPEG) adjunta: el robot 'mira' por
        la camara y describe lo que ve. Sin grounding (no tiene sentido buscar
        con una imagen); responseSchema para JSON estructurado."""
        b64 = base64.b64encode(image_bytes).decode('ascii')
        contents = []
        for turn in (history or []):
            contents.append({'role': turn['role'],
                             'parts': [{'text': turn['text']}]})
        contents.append({'role': 'user', 'parts': [
            {'text': instruction or 'Describe lo que ves.'},
            {'inlineData': {'mimeType': 'image/jpeg', 'data': b64}},
        ]})
        payload = {
            'systemInstruction': {'parts': [{'text': self._VISION_SYSTEM}]},
            'contents': contents,
            'generationConfig': {
                'temperature': 0.4,
                'responseMimeType': 'application/json',
                'responseSchema': {
                    'type': 'OBJECT',
                    'properties': {
                        'emotion':   {'type': 'STRING'},
                        'intensity': {'type': 'NUMBER'},
                        'behavior':  {'type': 'STRING'},
                        'say':       {'type': 'STRING'},
                    },
                    'required': ['emotion', 'intensity', 'behavior', 'say'],
                },
            },
        }
        body = self._call(payload, timeout)
        return self._parse(body) if body is not None else None


# --------------------------------------------------------------------------- #
#  Nodo ROS 2                                                                  #
# --------------------------------------------------------------------------- #
class VoiceCommandNode(Node if HAS_ROS else object):

    _conv_started = float('-inf')
    _running = True
    _LOCAL_TTL = 6.0
    _SLOT_TTL = 8.0
    _MAX_SPEECH_MUTE_SEC = 60.0  # por reproducción, incluido el margen anti-eco

    def __init__(self):
        super().__init__('voice_command_node')

        self.declare_parameter('husky_host',       '192.168.1.32')
        self.declare_parameter('husky_mcp_port',   3000)
        self.declare_parameter('husky_ssh_user',   'root')
        self.declare_parameter('husky_audio_dir',  '/opt/user/mtp/audio')
        self.declare_parameter('model_path',       '/home/mimavi/vosk-model-es')
        self.declare_parameter('window_sec',       5)
        self.declare_parameter('rec_margin',       3.5)
        self.declare_parameter('sample_rate',      16000)
        self.declare_parameter('vad_rms_threshold', 0.010)
        self.declare_parameter('wake_word',        '')      # vacío = solo reglas locales
        self.declare_parameter('self_mute_margin', 1.5)
        self.declare_parameter('tts_speed',        130)     # para estimar duracion del mute
        self.declare_parameter('tmp_dir',          '/tmp')
        self.declare_parameter('enabled',          True)
        # Clave Gemini: si vacia, lee GEMINI_API_KEY del entorno.
        # NO poner el valor real en el YAML (el repo es publico).
        self.declare_parameter('gemini_api_key',   '')
        self.declare_parameter('gemini_model',     'gemini-2.5-flash-lite')
        # Busqueda de Google (grounding): permite responder datos reales
        # (tiempo, noticias...). Gratis hasta 1500 consultas/dia.
        self.declare_parameter('gemini_grounding', True)
        # Modo conversacion: tras hablar con el LLM, sigue activo este tiempo sin
        # repetir la wake-word (frases sueltas con "robot" cada vez pierden la
        # gracia). La ventana cuenta desde que el robot TERMINA de hablar la
        # respuesta (no desde que el LLM respondio). 0 = desactivado.
        self.declare_parameter('conversation_sec', 45.0)
        # Captura de audio: 'local' = microfono INMP441 por I2S con arecord
        # (sin latencia de red); 'huskylens' = micro de la camara por su MCP.
        self.declare_parameter('audio_source',     'local')
        self.declare_parameter('alsa_device',      'plughw:1,0')
        self.declare_parameter('mic_gain_db',      10.0)   # el INMP441 da nivel bajo
        self.declare_parameter('capture_rate',     48000)  # Hz nativos de la tarjeta I2S
        self.declare_parameter('capture_channels', 2)

        self._host       = self.get_parameter('husky_host').value
        port             = int(self.get_parameter('husky_mcp_port').value)
        self._ssh_user   = self.get_parameter('husky_ssh_user').value
        self._audio_dir  = self.get_parameter('husky_audio_dir').value.rstrip('/')
        self._model_path = self.get_parameter('model_path').value
        self._window     = max(2, int(self.get_parameter('window_sec').value))
        self._margin     = max(2.5, float(self.get_parameter('rec_margin').value))
        self._rate       = int(self.get_parameter('sample_rate').value)
        self._vad_thr    = float(self.get_parameter('vad_rms_threshold').value)
        self._wake       = normalize(self.get_parameter('wake_word').value.strip())
        self._mute_marg  = min(self._MAX_SPEECH_MUTE_SEC,
                               max(0.0, float(self.get_parameter('self_mute_margin').value)))
        self._tts_speed  = max(1, int(self.get_parameter('tts_speed').value))
        self._tmp        = self.get_parameter('tmp_dir').value.rstrip('/')
        self._enabled    = bool(self.get_parameter('enabled').value)
        self._source     = self.get_parameter('audio_source').value.strip().lower()
        self._alsa_dev   = self.get_parameter('alsa_device').value
        self._mic_gain   = float(self.get_parameter('mic_gain_db').value)
        self._cap_rate   = int(self.get_parameter('capture_rate').value)
        self._cap_ch     = int(self.get_parameter('capture_channels').value)
        self._conv_sec   = float(self.get_parameter('conversation_sec').value)

        # Opciones SSH con conexion maestra persistente (ControlMaster): evita
        # el handshake en cada transferencia. La WiFi de la HuskyLens es lenta
        # (scp con handshake ~2s; reusando conexion ~0.5s).
        self._ssh_cm = [
            '-o', 'BatchMode=yes',
            '-o', 'StrictHostKeyChecking=accept-new',
            '-o', 'ControlMaster=auto',
            '-o', 'ControlPath=/tmp/vc-ssh-%r@%h:%p',
            '-o', 'ControlPersist=120',
        ]

        # NLU: Gemini si hay clave; si no, palabras clave locales como fallback.
        api_key = (self.get_parameter('gemini_api_key').value
                   or os.environ.get('GEMINI_API_KEY', ''))
        gemini_model = self.get_parameter('gemini_model').value
        grounding = bool(self.get_parameter('gemini_grounding').value)
        if api_key:
            self._gemini = GeminiClient(api_key, model=gemini_model,
                                        grounding=grounding,
                                        logger=self.get_logger().warn)
            self.get_logger().info('NLU: Gemini activo  modelo=%s  busqueda=%s.'
                                   % (gemini_model, 'si' if grounding else 'no'))
        else:
            self._gemini = None
            self.get_logger().info(
                'NLU: palabras clave locales (configura GEMINI_API_KEY para LLM).')

        self._rules = DEFAULT_RULES
        self._mute_lock = threading.Lock()
        self._mute_until = 0.0
        self._speaking_until = 0.0
        self._speech_hint = None
        self._running = True
        self._slot_locks = [threading.Lock(), threading.Lock()]
        self._slot_generation = [0, 0]
        # Estado del modo conversacion (feature 'mantener charla 30s').
        self._conv_until = 0.0      # timestamp hasta el que seguimos "en charla"
        self._history = []          # turnos [{'role','text'}] para memoria del LLM

        self.declare_parameter('mission_voice_enabled', False)
        self._mission_voice = MissionVoice() if self.get_parameter('mission_voice_enabled').value else None

        # Publicadores
        self._pub_raw      = self.create_publisher(String, '/robot/voice_raw',     10)
        self._pub_emotion  = self.create_publisher(String, '/robot_eyes/emotion',  10)
        self._pub_behavior = self.create_publisher(String, '/robot_eyes/behavior', 10)
        self._pub_say      = self.create_publisher(String, '/robot/say',           10)
        # Modo de voz del TTS ('normal' | 'furby'), cambiable por voz.
        self._pub_voice_mode = self.create_publisher(String, '/robot/voice_mode', 10)
        # Control del TTS: 'stop' | 'repeat' | 'vol_up' | 'vol_down'.
        self._pub_tts_ctrl = self.create_publisher(String, '/robot/tts_control', 10)
        # Control de la mirada por camara: 'follow' | 'rest' | 'emotion_on/off'.
        self._pub_gaze_ctrl = self.create_publisher(String, '/robot/gaze_control', 10)

        # Auto-mute mientras el robot habla. Dos fuentes:
        #  - /robot/say: estimacion al publicar (cubre el hueco mientras Piper
        #    genera el audio, antes de que empiece a sonar).
        #  - /robot_eyes/behavior 'speaking'/'speaking_stop': el TTS las publica
        #    al empezar y terminar el audio REAL -> mute exacto, sin depender de
        #    estimaciones (evita que el micro capte el final de la propia voz).
        self.create_subscription(String, '/robot/say', self._cb_say_seen, 10)
        self.create_subscription(String, '/robot_eyes/behavior',
                                 self._cb_behavior_seen, 10)

        if self._mission_voice is not None:
            threading.Thread(target=self._mission_status_loop, daemon=True).start()

        if not HAS_VOSK:
            self.get_logger().error(
                'Vosk no esta instalado (pip install vosk). Nodo inactivo.')
            return
        if not os.path.isdir(self._model_path):
            self.get_logger().error(
                'Modelo Vosk no encontrado en %s. Nodo inactivo.' % self._model_path)
            return

        self.get_logger().info('Cargando modelo Vosk desde %s ...' % self._model_path)
        self._model = Model(self._model_path)
        self.get_logger().info('Modelo Vosk cargado.')

        self._mcp = McpSseClient('http://%s:%d' % (self._host, port),
                                 logger=self.get_logger().warn)
        self._queue = queue.Queue(maxsize=8)

        if self._enabled:
            self.create_timer(0.25, self._conversation_tick,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            threading.Thread(target=self._record_loop, daemon=True).start()
            threading.Thread(target=self._worker_loop, daemon=True).start()
            mic = ('INMP441 local %s' % self._alsa_dev if self._source == 'local'
                   else 'HuskyLens %s' % self._host)
            self.get_logger().info(
                'Comandos de voz ACTIVOS  mic=%s  ventana=%ds  wake=%r  nlu=%s'
                % (mic, self._window, self._wake or '(siempre)',
                   'gemini' if self._gemini else 'reglas'))
        else:
            self.get_logger().info('Comandos de voz deshabilitados (enabled=false).')

    # ----------------------------------------------------------- auto-mute
    def _cb_say_seen(self, msg):
        words = len(msg.data.split())
        if not words:
            return
        now = time.monotonic()
        duration = words * 60.0 / self._tts_speed
        with self._mute_lock:
            self._speech_hint = (now + 15.0, duration)
            estimate = min(self._MAX_SPEECH_MUTE_SEC, duration + self._mute_marg)
            self._mute_until = max(self._mute_until, now + estimate)

    def _cb_behavior_seen(self, msg):
        behavior = msg.data.strip()
        now = time.monotonic()
        with self._mute_lock:
            if behavior == 'speaking' and now >= self._speaking_until:
                # /robot/say da una estimación reciente. «repite» puede iniciar
                # reproducción sin un /robot/say asociado.
                timeout = 20.0
                if self._speech_hint is not None:
                    expires, duration = self._speech_hint
                    if now <= expires:
                        timeout = max(12.0, 1.5 * duration + 5.0)
                self._speech_hint = None
                self._mute_until = 0.0
                self._speaking_until = now + min(
                    self._MAX_SPEECH_MUTE_SEC, timeout + self._mute_marg)
            elif behavior == 'speaking_stop':
                self._speaking_until = 0.0
                self._mute_until = max(self._mute_until, now + self._mute_marg)
                if self._conv_until > now:
                    self._renew_conversation_locked(now)

    def _muted(self):
        now = time.monotonic()
        with self._mute_lock:
            expired = 0.0 < self._speaking_until <= now
            if expired:
                self._speaking_until = 0.0
            muted = now < max(self._mute_until, self._speaking_until)
        if expired:
            self.get_logger().warn('TTS sin speaking_stop: expiró el silencio de reproducción.')
        return muted

    def _expire_conversation_locked(self, now):
        if 0 < self._conv_until <= now:
            self._conv_until = 0.0
            self._publish(self._pub_behavior, 'conversation_stop')

    def _renew_conversation_locked(self, now):
        if self._conv_sec <= 0 or not self._running:
            return
        self._expire_conversation_locked(now)
        if self._conv_until == 0:
            self._conv_started = now
        deadline = now + self._conv_sec
        if deadline > self._conv_until:
            self._conv_until = deadline
            self._publish(self._pub_behavior, 'conversation_start')

    def _conversation_tick(self):
        with self._mute_lock:
            self._expire_conversation_locked(time.monotonic())

    def _enqueue(self, payload, captured, ttl, generation=None):
        try:
            self._queue.put_nowait((payload, captured, time.monotonic() + ttl, generation))
        except queue.Full:
            self.get_logger().warn('Cola de voz llena: descartada la entrada nueva.')

    def _voice_expired(self, deadline):
        expired = time.monotonic() >= deadline
        if expired:
            self.get_logger().warn('Entrada de voz caducada; descartada.')
        return expired

    # ------------------------------------------------------------ grabacion
    def _record_loop(self):
        if self._source == 'local':
            self._record_loop_local()
        else:
            self._record_loop_husky()

    def _record_loop_local(self):
        """Captura del INMP441 con reconocimiento en STREAMING: un unico arecord
        continuo alimenta a Vosk chunk a chunk; Vosk detecta el fin de frase
        (endpointing) y devuelve el texto en cuanto dejas de hablar -> minima
        latencia, sin ventanas fijas. Mantener el stream I2S siempre abierto
        ademas evita los 'click' del MAX98357A. Durante el TTS se descarta el
        audio (auto-mute) para no oirse a si mismo."""
        if not HAS_AUDIOOP:
            self.get_logger().error(
                'audioop no disponible (Python >= 3.13?). Captura local imposible; '
                'usa audio_source: huskylens o instala audioop-lts.')
            return
        cmd = ['arecord', '-q', '-D', self._alsa_dev, '-f', 'S32_LE',
               '-r', str(self._cap_rate), '-c', str(self._cap_ch), '-t', 'raw']
        gain = 10.0 ** (self._mic_gain / 20.0)
        while self._running:
            try:
                proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                        stderr=subprocess.DEVNULL)
            except Exception as e:
                self.get_logger().warn('arecord no arranco: %s' % e)
                time.sleep(1.0)
                continue
            rec = KaldiRecognizer(self._model, self._rate)
            rec.SetWords(False)
            rs_state = None          # estado del resample (streaming)
            speech_started = None
            partial_on = False       # ya se ha senalado 'listening' esta frase
            try:
                while self._running:
                    chunk = proc.stdout.read(8192)
                    if not chunk:
                        break
                    if self._muted():
                        # Reinicia el reconocedor para no mezclar la voz del
                        # robot con la siguiente frase del usuario.
                        if partial_on or rs_state is not None:
                            rec = KaldiRecognizer(self._model, self._rate)
                            rec.SetWords(False)
                            rs_state = None
                            partial_on = False
                            speech_started = None
                        continue
                    # 48 kHz S32 estereo -> 16 kHz mono 16-bit con ganancia.
                    # L/R del INMP441 a GND -> canal izquierdo.
                    mono = audioop.tomono(chunk, 4, 1, 0)
                    mono = audioop.lin2lin(mono, 4, 2)
                    mono, rs_state = audioop.ratecv(mono, 2, 1, self._cap_rate,
                                                    self._rate, rs_state)
                    if gain != 1.0:
                        mono = audioop.mul(mono, 2, gain)
                    if rec.AcceptWaveform(mono):
                        text = json.loads(rec.Result()).get('text', '').strip()
                        partial_on = False
                        if text:
                            captured = speech_started if speech_started is not None else time.monotonic()
                            self._enqueue(text, captured, self._LOCAL_TTL)
                        speech_started = None
                    elif not partial_on:
                        p = json.loads(rec.PartialResult()).get('partial', '').strip()
                        if p:
                            # Feedback inmediato: ojos atentos al detectar voz.
                            partial_on = True
                            speech_started = time.monotonic()
                            self._publish(self._pub_behavior, 'listening')
            except Exception as e:
                self.get_logger().warn('captura local fallo: %s' % e)
            finally:
                try:
                    proc.terminate()
                    proc.wait(timeout=2)
                except Exception:
                    pass
            if self._running:
                time.sleep(0.5)   # reintenta el stream si arecord murio

    def _record_loop_husky(self):
        if not self._mcp.connect():
            self.get_logger().warn('No se pudo conectar al MCP para grabar; reintentando...')
        self._open_ssh_master()
        slot = 0
        while self._running:
            # Si el robot esta hablando, espera a que termine antes de grabar
            # (el micro captaria la propia voz del robot).
            while self._muted() and self._running:
                time.sleep(0.2)
            if not self._running:
                break
            locked = self._slot_locks[slot]
            if not locked.acquire(blocking=False):
                slot = 1 - slot
                time.sleep(0.20)
                continue
            try:
                self._slot_generation[slot] += 1
                generation = self._slot_generation[slot]
                captured = time.monotonic()
                started = self._start_recording(slot)
            except Exception:
                self.get_logger().warn('Falló el inicio de grabación Husky.')
                started = False
            finally:
                locked.release()
            # El firmware tarda ~3s EXTRA en finalizar el MP3 tras la ventana;
            # lanzar otra grabacion antes ABORTA la anterior (medido: 5s de
            # audio -> fichero visible a los ~8s). De ahi el margen.
            time.sleep(self._window + self._margin)
            # Si la ventana cayo en periodo de mute (TTS), se descarta.
            if started and self._running and not self._muted():
                self._enqueue(slot, captured, self._SLOT_TTL, generation)
            slot = 1 - slot

    def _start_recording(self, slot):
        ok, info = self._mcp.call_tool(
            'multimedia_control',
            {'operation': 'start_recording_audio', 'duration': self._window,
             'filename': 'voice_rec_%d.mp3' % slot})
        if not ok:
            self.get_logger().warn('start_recording_audio fallo: %s' % info)
        return ok

    # ----------------------------------------------------------- procesado
    def _worker_loop(self):
        while self._running:
            try:
                item = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                payload, captured, deadline, generation = item
                if not self._running or self._voice_expired(deadline):
                    continue
                if generation is None:
                    self._handle_text(payload, captured, deadline)
                else:
                    self._process_husky(payload, captured, deadline, generation)
            except Exception as e:
                self.get_logger().warn('Procesado de voz fallo: %s' % e)

    def _handle_text(self, text, captured, deadline):
        """Publica y despacha un texto ya reconocido (camino local streaming).
        El dispatch corre aqui, en el worker, para no bloquear la captura."""
        if not text or not self._running or self._voice_expired(deadline):
            return
        # Privacidad: el texto solo en DEBUG; en INFO, cuantas palabras.
        self.get_logger().info('Voz reconocida (%d palabras).' % len(text.split()))
        self.get_logger().debug('Voz: "%s"' % text)
        self._publish(self._pub_raw, text)
        self._dispatch(text, captured)

    def _open_ssh_master(self):
        """Abre (o reabre) la conexion SSH maestra reusable hacia la HuskyLens."""
        try:
            subprocess.run(
                ['ssh'] + self._ssh_cm + ['%s@%s' % (self._ssh_user, self._host), 'true'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
        except Exception:
            pass

    def _process_husky(self, slot, captured, deadline, generation):
        base = 'voice_rec_%d.mp3' % slot
        mp3 = os.path.join(self._tmp, base)
        wav = os.path.join(self._tmp, 'voice_rec_%d.wav' % slot)

        try:
            with self._slot_locks[slot]:
                if self._slot_generation[slot] != generation:
                    self.get_logger().warn('Slot de voz sobrescrito; descartado.')
                    return
                if self._voice_expired(deadline) or not self._fetch_husky(base, mp3, deadline):
                    return
            if self._voice_expired(deadline):
                return
            subprocess.run(
                ['sox', mp3, '-r', str(self._rate), '-c', '1', '-b', '16', wav],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=max(.01, deadline - time.monotonic()))
            if not self._voice_expired(deadline):
                self._finish(wav, captured, deadline)
        finally:
            self._cleanup(mp3, wav)

    def _fetch_husky(self, base, mp3, deadline):
        # Traer el MP3 con 'ssh cat' sobre la conexion maestra (un solo
        # round-trip de datos, mucho mas rapido que scp en esta WiFi). Con
        # reintentos por si el fichero tarda unas decimas en finalizar.
        remote = "%s/%s" % (self._audio_dir, base)
        ok = False
        for attempt in range(3):
            if self._voice_expired(deadline):
                return False
            with open(mp3, 'wb') as fh:
                r = subprocess.run(
                    ['ssh'] + self._ssh_cm + ['%s@%s' % (self._ssh_user, self._host),
                                              "cat '%s'" % remote],
                    stdout=fh, stderr=subprocess.DEVNULL,
                    timeout=max(.01, deadline - time.monotonic()))
            if r.returncode == 0 and os.path.getsize(mp3) > 0:
                ok = True
                break
            time.sleep(0.5)
        if not ok:
            self.get_logger().warn('No se pudo traer %s tras 3 intentos' % base)
        return ok

    def _finish(self, wav, captured, deadline):
        if not self._has_speech(wav) or self._voice_expired(deadline):
            return
        self._publish(self._pub_behavior, 'listening')
        self._handle_text(self._transcribe(wav), captured, deadline)

    def _has_speech(self, wav_path):
        try:
            out = subprocess.run(['sox', wav_path, '-n', 'stat'],
                                 capture_output=True, text=True, timeout=10)
            for line in out.stderr.splitlines():
                if 'RMS' in line and 'amplitude' in line:
                    rms = float(line.split(':')[1].strip())
                    return rms >= self._vad_thr
        except Exception:
            return True   # ante la duda, intenta transcribir
        return True

    def _transcribe(self, wav_path):
        wf = wave.open(wav_path, 'rb')
        rec = KaldiRecognizer(self._model, wf.getframerate())
        rec.SetWords(False)
        text = ''
        while True:
            data = wf.readframes(4000)
            if len(data) == 0:
                break
            if rec.AcceptWaveform(data):
                text += ' ' + json.loads(rec.Result()).get('text', '')
        text += ' ' + json.loads(rec.FinalResult()).get('text', '')
        wf.close()
        return text.strip()

    # ------------------------------------------------------------------ NLU
    # Saludos cortos que pueden ir antes de la wake-word ('oye robot ...').
    # Sin ellos, 'robot' tiene que ser la primera palabra: asi 'el robot del
    # taller' o 'hablemos de robotica' no abren la conversacion con el LLM.
    _WAKE_GREETINGS = frozenset(('oye', 'hola', 'eh', 'ey', 'hey', 'mira',
                                 'bueno', 'vale', 'buenas'))

    def _wake_instruction(self, norm):
        """Si la frase normalizada empieza por la wake-word, como mucho tras dos
        saludos cortos, devuelve la instruccion sin ella (o la frase entera si
        no queda nada). Si no va dirigida al robot, devuelve None."""
        if not self._wake:
            return None
        words = norm.split()
        wake = self._wake.split()
        i = 0
        while (i < 2 and i < len(words) and words[i] in self._WAKE_GREETINGS
               and words[i:i + len(wake)] != wake):
            i += 1
        if words[i:i + len(wake)] != wake:
            return None
        return ' '.join(words[i + len(wake):]) or norm

    def _dispatch(self, text, captured=None):
        """NLU hibrido para no malgastar la cuota de Gemini:
          - Si el texto no empieza por el wake-word (se admite antes un saludo
            corto: 'oye robot', 'hola robot'): SOLO reglas locales (gratis,
            offline). El robot sigue "siempre activo" para comandos basicos
            (ponte feliz, hola...) sin gastar ni una llamada al LLM.
          - Si empieza por el wake-word ('robot'): se manda la instruccion (sin la
            palabra) a Gemini para entender lenguaje natural libre. Si Gemini
            falla o no esta configurado, cae a las reglas locales.
        Asi solo las frases dirigidas explicitamente al robot consumen cuota.
        """
        norm = normalize(text)
        voice = getattr(self, '_mission_voice', None)
        if voice is not None:
            result = voice.command(norm, time.monotonic())
            if result is not None:
                order, speech = result
                if order:
                    try:
                        self._mission_voice.request(order)
                    except (OSError, ValueError):
                        speech = 'No he podido enviar la solicitud de misión.'
                if speech:
                    self._publish(self._pub_say, speech)
                return

        # ¿La frase va dirigida al LLM? Dos vias:
        #  - empieza por la wake-word ('robot ...', 'oye robot ...'), o
        #  - seguimos dentro de la ventana de conversacion (no hay que repetir
        #    'robot' en cada frase). Cada respuesta del LLM reinicia la ventana.
        with self._mute_lock:
            now = time.monotonic()
            self._expire_conversation_locked(now)
            if captured is not None and captured < self._conv_started:
                self.get_logger().warn('Frase anterior a la conversación actual; descartada.')
                return
            in_conv = now < self._conv_until
        engaged = False
        instruction = norm
        wake_instruction = self._wake_instruction(norm)
        if wake_instruction is not None:
            if not in_conv:
                self._history = []          # arranca una conversacion nueva
            engaged = True
            instruction = wake_instruction
        elif in_conv:
            engaged = True                  # charla en curso: frase directa
            instruction = norm

        if engaged and self._gemini:
            # Acuse inmediato de "te he oido" ANTES de llamar al LLM: bip corto
            # + ojos pensando. Asi se sabe que cogio la instruccion y no se
            # repite. (El bip lo emite el TTS por /robot/tts_control.)
            try:
                self._publish(self._pub_tts_ctrl, 'beep:ack')
                self._publish(self._pub_behavior, 'thinking_loop')
                if self._wants_vision(instruction):
                    ok = self._vision_flow(instruction)
                else:
                    ok = self._dispatch_gemini(instruction)
            except Exception:
                # Si alguna salida ya pudo publicarse, no repetir con reglas.
                self.get_logger().warn('Fallo al aplicar la respuesta de voz; turno descartado.')
                return
            finally:
                self._publish(self._pub_behavior, 'thinking_loop_stop')
            if ok:
                with self._mute_lock:
                    self._renew_conversation_locked(time.monotonic())
                return
            norm = instruction              # fallo del LLM -> reglas
        elif engaged:
            norm = instruction              # sin Gemini configurado -> reglas

        # Reglas locales: unico camino sin wake-word y fallback del LLM.
        self._dispatch_rules(norm)

    def _mission_status_loop(self):
        while self._running:
            try:
                state = self._mission_voice.get_status()
                speech = self._mission_voice.status(state, time.monotonic())
                if speech:
                    self._publish(self._pub_say, speech)
            except (OSError, ValueError):
                pass
            time.sleep(2)

    def _dispatch_gemini(self, instruction):
        """Llama a Gemini (con memoria de la conversacion) y publica el
        resultado. True si tuvo exito."""
        try:
            result = self._gemini.dispatch(instruction, history=self._history)
        except Exception:
            self.get_logger().warn('Fallo de Gemini antes de la respuesta.')
            return False
        if result is None:
            self.get_logger().warn('Gemini fallo; usando reglas de palabras clave.')
            return False
        # El LLM ha decidido que necesita VER por la camara para responder.
        if result.get('need_photo'):
            return self._vision_flow(instruction)
        # El LLM decide el modo de mirada/camara segun la intencion.
        if result.get('camera'):
            self._publish(self._pub_gaze_ctrl, result['camera'])
        if result['emotion']:
            # "emocion:intensidad" -> robot_eyes_node modula la expresion
            intensity = result.get('intensity', 1.0)
            self._publish(self._pub_emotion,
                          '%s:%.2f' % (result['emotion'], intensity))
        if result['behavior']:
            self._publish(self._pub_behavior, result['behavior'])
        if result['say']:
            self._publish(self._pub_say, result['say'])
        # Memoria conversacional: guarda el turno (acotada a los ultimos 6 =
        # 3 intercambios) para no disparar el gasto de tokens.
        self._history.append({'role': 'user',  'text': instruction})
        self._history.append({'role': 'model', 'text': result['say'] or '(accion)'})
        self._history = self._history[-6:]
        self.get_logger().info(
            'Gemini -> emocion=%s comportamiento=%s respuesta=%d caracteres.'
            % (result.get('emotion') or '-', result.get('behavior') or '-',
               len(result.get('say') or '')))
        self.get_logger().debug('Gemini -> %s' % result)
        return True

    # --------------------------------------------------------------- vision
    # Frases que piden ver por la camara. Ademas, en cualquier pregunta el LLM
    # puede decidir que necesita una foto (campo need_photo) y se dispara igual.
    VISION_KEYS = ['que ves', 'que estas viendo', 'que hay', 'que tienes delante',
                   'describe lo que ves', 'mira y dime', 'que ves ahora',
                   'que distingues', 'que aparece', 'usa la camara',
                   'mira con la camara', 'que ves tu', 'puedes ver']

    def _wants_vision(self, instruction):
        words = f' {instruction} '
        return any(f' {key} ' in words for key in self.VISION_KEYS)

    def _vision_flow(self, instruction):
        """Toma una foto con la HuskyLens, se la pasa a Gemini (vision) y dice
        lo que ve. Devuelve True salvo error irrecuperable (para no caer a
        reglas y repetir la frase)."""
        self._publish(self._pub_tts_ctrl, 'beep:wait')   # "procesando"
        try:
            img = self._capture_photo()
        except Exception:
            img = None
        if img is None:
            self._publish(self._pub_say, 'No he podido usar la camara ahora mismo.')
            return True
        try:
            result = self._gemini.dispatch_vision(img, instruction=instruction,
                                                  history=self._history)
        except Exception:
            result = None
        if result is None:
            self._publish(self._pub_say, 'No consigo distinguir lo que hay.')
            return True
        if result['emotion']:
            self._publish(self._pub_emotion, '%s:%.2f'
                          % (result['emotion'], result.get('intensity', 1.0)))
        if result['behavior']:
            self._publish(self._pub_behavior, result['behavior'])
        if result['say']:
            self._publish(self._pub_say, result['say'])
        # Memoria: deja constancia de que se miro (sin guardar la imagen).
        self._history.append({'role': 'user',  'text': instruction + ' [foto de la camara]'})
        self._history.append({'role': 'model', 'text': result['say'] or '(mira)'})
        self._history = self._history[-6:]
        self.get_logger().info('Vision -> respuesta=%d caracteres.'
                               % len(result.get('say') or ''))
        self.get_logger().debug('Vision -> %s' % result.get('say', ''))
        return True

    def _capture_photo(self):
        """take_photo en la HuskyLens (MCP) y trae el JPEG al Pi por ssh.
        Devuelve los bytes de la imagen o None."""
        ok, info = self._mcp.call_tool(
            'multimedia_control',
            {'operation': 'take_photo', 'resolution': '1280x720'}, timeout=20.0)
        if not ok:
            self.get_logger().warn('take_photo fallo: %s' % info)
            return None
        try:
            fname = json.loads(info).get('filename', '')
        except Exception:
            fname = ''
        if not fname:
            self.get_logger().warn('take_photo sin filename: %r' % info[:200])
            return None
        remote = '/opt/user/mtp/photo/%s' % fname
        try:
            r = subprocess.run(
                ['ssh'] + self._ssh_cm + ['%s@%s' % (self._ssh_user, self._host),
                                          "cat '%s'" % remote],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=20)
            if r.returncode == 0 and r.stdout:
                return r.stdout
            self.get_logger().warn('cat de la foto vacio (rc=%d)' % r.returncode)
        except Exception as e:
            self.get_logger().warn('No se pudo traer la foto: %s' % e)
        return None

    def _dispatch_rules(self, norm):
        words = f' {norm} '
        for rule in self._rules:
            if any(f' {key} ' in words for key in rule['keys']):
                # 'action' = logica especial (hora, fecha, callar, volumen...).
                if 'action' in rule:
                    self._run_action(rule['action'])
                # voice_mode primero: el TTS lo aplica antes de procesar el
                # 'say' de confirmacion (asi la confirmacion ya sale con la voz
                # nueva).
                if 'voice_mode' in rule:
                    self._publish(self._pub_voice_mode, rule['voice_mode'])
                if 'emotion' in rule:
                    self._publish(self._pub_emotion, rule['emotion'])
                if 'behavior' in rule:
                    self._publish(self._pub_behavior, rule['behavior'])
                if 'say' in rule:
                    self._publish(self._pub_say, rule['say'])
                # Privacidad: la frase de confirmacion solo en DEBUG.
                resumen = {k: v for k, v in rule.items() if k not in ('keys', 'say')}
                if 'say' in rule:
                    resumen['respuesta'] = '%d caracteres' % len(rule['say'])
                self.get_logger().info('Comando reconocido (reglas) -> %s' % resumen)
                self.get_logger().debug('Comando reconocido (reglas): "%s"'
                                        % rule.get('say', ''))
                return

    # ------------------------------------------------------------- acciones
    _DIAS = ['lunes', 'martes', 'miercoles', 'jueves', 'viernes', 'sabado',
             'domingo']
    _MESES = ['enero', 'febrero', 'marzo', 'abril', 'mayo', 'junio', 'julio',
              'agosto', 'septiembre', 'octubre', 'noviembre', 'diciembre']

    def _run_action(self, action):
        try:
            getattr(self, '_act_' + action)()
        except Exception as e:
            self.get_logger().warn('Accion %s fallo: %s' % (action, e))

    def _act_say_time(self):
        now = datetime.datetime.now()
        if now.minute == 0:
            txt = 'Son las %d en punto.' % now.hour
        else:
            txt = 'Son las %d y %d.' % (now.hour, now.minute)
        self._publish(self._pub_say, txt)

    def _act_say_date(self):
        now = datetime.datetime.now()
        txt = 'Hoy es %s, %d de %s.' % (self._DIAS[now.weekday()], now.day,
                                        self._MESES[now.month - 1])
        self._publish(self._pub_say, txt)

    def _act_countdown(self):
        self._publish(self._pub_say,
                      'Diez. Nueve. Ocho. Siete. Seis. Cinco. '
                      'Cuatro. Tres. Dos. Uno. Ya!')

    def _act_tts_stop(self):
        self._publish(self._pub_tts_ctrl, 'stop')

    def _act_tts_repeat(self):
        self._publish(self._pub_tts_ctrl, 'repeat')

    def _act_vol_up(self):
        self._publish(self._pub_tts_ctrl, 'vol_up')

    def _act_vol_down(self):
        self._publish(self._pub_tts_ctrl, 'vol_down')

    def _act_gaze_follow(self):
        self._publish(self._pub_gaze_ctrl, 'follow')

    def _act_gaze_rest(self):
        self._publish(self._pub_gaze_ctrl, 'rest')

    def _publish(self, pub, value):
        m = String(); m.data = value
        pub.publish(m)

    # -------------------------------------------------------------- helpers
    def _cleanup(self, *paths):
        for p in paths:
            try:
                os.remove(p)
            except OSError:
                pass

    def shutdown(self):
        with self._mute_lock:
            self._running = False
            if self._conv_until:
                self._conv_until = 0.0
                self._publish(self._pub_behavior, 'conversation_stop')


def main(args=None):
    if not HAS_ROS:
        return
    rclpy.init(args=args)
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
