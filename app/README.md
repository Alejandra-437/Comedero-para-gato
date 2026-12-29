# App móvil Michi Pass

App web para el teléfono que controla el comedero a través de Firebase Realtime Database.
Se instala en la pantalla de inicio como una app normal (Android e iPhone).

## Qué hace

| Pantalla | Qué permite | Nodos de Firebase |
|---|---|---|
| Inicio | Ver el peso del plato, si el comedero está en línea y la alerta de tolva vacía. Servir comida al instante. | `/dispositivo/*` |
| Horarios | Agregar, editar, activar/desactivar y borrar horarios de comida. | `/rutinas` |
| Historial | Ver cada comida servida, cuánto comió el gato y el registro de eventos. | `/historial_rutinas`, `/logs` |
| Ajustes | Cambiar la URL de la base de datos. | — |

La app usa exactamente los mismos nodos que el código del ESP32 (`comedero/comedero.ino`), así que no hay que cambiar nada en Firebase para que funcionen juntos.

## Cómo ponerla en el teléfono

La app tiene que estar publicada en una dirección `https://`. La forma más fácil, gratis, es GitHub Pages:

1. Sube la carpeta `app` a tu repositorio de GitHub (`Comedero-para-gato`).
2. En GitHub entra a **Settings → Pages**.
3. En **Source** elige **Deploy from a branch**, la rama `main` y la carpeta `/ (root)`. Guarda.
4. Espera uno o dos minutos. La app queda en:
   `https://TU-USUARIO.github.io/Comedero-para-gato/app/`
5. Abre esa dirección en el teléfono:
   - **Android (Chrome):** menú ⋮ → **Agregar a la pantalla principal** o **Instalar app**.
   - **iPhone (Safari):** botón Compartir → **Agregar a inicio**.

Alternativa: Firebase Hosting (`npm install -g firebase-tools`, `firebase init hosting` eligiendo la carpeta `app`, y `firebase deploy`).

## Reglas de Firebase (importante)

Si la base se creó en "modo de prueba", sus reglas **vencen a los 30 días** y después todo
(el ESP32 y la app) recibe error 401. Entra a **Firebase Console → Realtime Database → Reglas**
y reemplázalas por estas. Permiten solo los nodos que usa el comedero y validan los horarios:

```json
{
  "rules": {
    "dispositivo": { ".read": true, ".write": true },
    "rutinas": {
      ".read": true,
      "$id": {
        ".write": true,
        ".validate": "newData.child('hora').isString() && newData.child('hora').val().matches(/^[0-2][0-9]:[0-5][0-9]$/) && newData.child('gramos').isNumber() && newData.child('gramos').val() > 0 && newData.child('gramos').val() <= 200"
      }
    },
    "historial_rutinas": { ".read": true, ".write": true },
    "logs": { ".read": true, ".write": true }
  }
}
```

Estas reglas siguen sin pedir inicio de sesión, porque el ESP32 se conecta sin usuario.
Cualquiera que conozca la URL de la base podría leer o cambiar estos datos, así que no la publiques.
El siguiente paso para un producto real sería agregar Firebase Authentication al ESP32 y a la app.
