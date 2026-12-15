# FM1 Loader — T-Embed CC1101

Cargador de firmware para el sintetizador **FM-1**, pensado para funcionar íntegramente desde una tarjeta microSD y con una interfaz mínima de encoder + botón.

Es un port de [FM1 Flip](https://github.com/chrisdiana/fm1-flip) a la **LilyGo T-Embed CC1101**. No usa Wi-Fi, web ni red: conectas el FM-1 por USB-C a la T-Embed, eliges un firmware o un backup y listo.

- Versión actual: **v1.7**
- Placa: LilyGo T-Embed CC1101 (ESP32-S3, 16 MB flash, PSRAM)
- Licencia: **GPL-3.0** (ver `LICENSE.txt`)

## Características

- **Instalar firmware** desde `/fm1/*.fwsc`, con validación completa del paquete antes de borrar nada.
- **Backup completo** del FM-1 (1 MiB) en `/backups`, con metadatos verificados (CRC32, `flash_id`, `chip_key`, `unique_id` y firmware detectado).
- **Restaurar backup** con dos modos:
  - `RESTORE + COPY`: guarda primero una copia de seguridad fresca y verificada en la SD.
  - `RESTORE FAST`: restauración directa, sin copia previa. Mantiene todas las comprobaciones (identidad, CRC, regiones protegidas, escritura solo de sectores cambiados y verificación de lectura), pero **no hay copia para deshacer**.
- **Borrar archivos** desde las propias listas de Firmware y Backups.
- **Nombres de backup** letra a letra: girar cambia la letra, pulsar acepta y avanza (`A-Z`, `0-9`, `-`, `_`, hasta 16 caracteres).
- **Estado del dispositivo**: modo, flash ID, firmware, unique ID, espacio libre en SD y número de archivos.
- **Apagado/encendido** mediante el PMU BQ25896; para volver a encender hay que reconectar el cable USB-C.
- Escritura segura: nunca toca las regiones de arranque/calibración (primeros 16 KB y último sector de 4 KB del flash de 1 MiB).

## Controles

| Acción | Control |
|---|---|
| Mover el cursor | Girar el encoder |
| Seleccionar / aceptar | Pulsar el encoder |
| Volver / cancelar | Botón GPIO6 |
| Detener el FM-1 | Mantener pulsado el encoder |

## Estructura de la microSD

La tarjeta debe estar en FAT32. El firmware crea las carpetas si no existen.

```text
/fm1/        firmware .fwsc
/backups/    backups .bin + .json
```

Cada backup necesita su `.json` de metadatos para poder restaurarse. Los `.bin` sin `.json` se pueden borrar desde `Delete`, pero no restaurar.

## Compilar

Necesitas [PlatformIO Core](https://platformio.org/install/cli) o la extensión de PlatformIO para VS Code.

```bash
pio run -e tembed
pio run -e tembed -t upload
```

La primera compilación descarga el platform pioarduino y el toolchain de ESP32-S3 (varios cientos de MB). El resultado queda en `.pio/build/tembed/firmware.bin`.

La configuración de TFT_eSPI y XPowersLib está incluida en `lib/`, por lo que el build no depende de versiones externas de esas librerías.

## Flashear el binario publicado

En `releases/` hay dos archivos:

- `fm1-loader-tembed-v1.7-full.bin`: imagen completa (bootloader + tabla de particiones + aplicación). Recomendada para la primera instalación o para recuperar la placa.
- `fm1-loader-tembed-v1.7-app.bin`: solo la aplicación, para actualizar una T-Embed que ya tiene este esquema de particiones.

Con `esptool` (incluido con PlatformIO o instalable con `pip install esptool`):

```bash
# Imagen completa, desde 0x0
esptool --chip esp32s3 --port COMx --baud 921600 write-flash 0x0 fm1-loader-tembed-v1.7-full.bin

# Solo aplicación, desde 0x10000
esptool --chip esp32s3 --port COMx --baud 921600 write-flash 0x10000 fm1-loader-tembed-v1.7-app.bin
```

Sustituye `COMx` por el puerto de la T-Embed. Si no aparece, mantén pulsado el botón **BOOT** mientras conectas el USB-C.

Al arrancar, el splash muestra `v1.7`; así puedes confirmar que se ha flasheado la versión correcta.

## Notas y limitaciones

- Solo trabaja con el FM-1 y rechaza dispositivos con otra identidad (`flash_id`, `chip_key` o `unique_id` distintos).
- El modo `RESTORE FAST` no crea copia de seguridad: si restauras el backup equivocado no hay deshacer en la SD.
- No se ha portado el catálogo online, el servidor web ni el diagnóstico de red del proyecto original; este port es intencionadamente offline.
- Proyecto comunitario, sin relación con el fabricante del FM-1 ni con LilyGo. Úsalo bajo tu responsabilidad y conserva siempre un backup.
  ## 🎥 Demo

<div align="center">
  <a href="http://www.youtube.com/watch?v=OV1eiRygnL4" target="_blank">
    <img src="https://img.youtube.com/vi/OV1eiRygnL4/hqdefault.jpg" alt="FM1 Loader en LilyGo T-Embed CC1101" width="300" />
  </a>
</div>


### Antes de flashear: haz una copia de seguridad

El FM1 Loader ya guarda un backup verificado antes de escribir, pero si el FM-1
alguna vez no arranca, la recuperación se hace por el modo de descarga USB del chip.

Para eso puedes usar M-Flasher (herramienta de terceros, gratuita y de código
abierto, sin relación con M-VAVE ni con este proyecto):

https://jvitkauskas.github.io/m-apps/flasher/

Permite leer el flash completo del FM-1 y restaurarlo después.

Flashear un dispositivo siempre implica cierto riesgo. Este firmware se ofrece
tal cual, sin garantía (GPL-3.0). Úsalo bajo tu responsabilidad y conserva siempre
una copia de tu flash original.

### Before flashing: make a backup

FM1 Loader already stores a verified backup before writing, but if the FM-1 ever
fails to boot, recovery is done through the chip's USB download mode.

For that you can use M-Flasher (third-party, free and open source, not affiliated
with M-VAVE or with this project):

https://jvitkauskas.github.io/m-apps/flasher/

It can read the FM-1's full flash and restore it later.

Flashing any device carries some risk. This firmware is provided as is, without
warranty (GPL-3.0). Use at your own risk and always keep a copy of your original flash.

## Créditos y licencia

Este proyecto parte de **[FM1 Flip](https://github.com/chrisdiana/fm1-flip)**, de chrisdiana y colaboradores, publicado bajo GPL-3.0. El núcleo de validación/escritura y el transporte USB se conservan del proyecto original; la interfaz, el port a T-Embed y los modos de restauración son nuevos. Ver `NOTICE` para el detalle.

Se distribuye bajo **GNU GPL v3**. Puedes copiarlo, modificarlo y redistribuirlo manteniendo la misma licencia y ofreciendo el código fuente correspondiente.

Canales del autor: [@Antoniojlara](https://www.youtube.com/@Antoniojlara) · [@toniolg81](https://www.tiktok.com/@toniolg81) · GitHub: [antoniojlara](https://github.com/antoniojlara)
