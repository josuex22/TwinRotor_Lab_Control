# Uso de inteligencia artificial

Durante el desarrollo del proyecto Twin-Rotor se utilizaron herramientas de inteligencia artificial como apoyo para el modelado matemático, la simulación, la identificación experimental de la planta, el diseño del controlador PID y la elaboración de la documentación técnica.

Los siguientes prompts corresponden a una selección de las instrucciones utilizadas durante el proyecto. Algunos fueron resumidos, agrupados o corregidos en su redacción, manteniendo su propósito original.

## 1. ChatGPT

### Prompt 1. Validación experimental del modelo matemático

> Utiliza los datos experimentales disponibles de nuestra planta para realizar pruebas en MATLAB y determinar qué tan bien los modelos matemáticos representan su comportamiento real.
>
> Compara las respuestas obtenidas mediante simulación con las mediciones experimentales de posición angular. Analiza las diferencias encontradas y determina cuáles son las limitaciones de los modelos utilizados.
>
> A partir de los resultados, plantea cómo podríamos mejorar el modelo y obtener un controlador PID que se ajuste mejor al comportamiento de la planta física.

**Propósito:** evaluar los modelos matemáticos mediante datos experimentales y establecer un procedimiento para mejorar el diseño del controlador.

### Prompt 2. Análisis del sistema compensado

> Genera en MATLAB la respuesta ante un escalón del sistema utilizando el nuevo controlador PID que sintonizamos.
>
> Obtén también el lugar geométrico de las raíces del sistema compensado. Asegúrate de representar todos los polos, incluso aquellos que son difíciles de distinguir debido a las diferencias de escala.
>
> Genera las gráficas de manera que puedan incorporarse al informe técnico y permitan analizar el comportamiento del controlador y la estabilidad del sistema.

**Propósito:** analizar y representar gráficamente el comportamiento del sistema compensado.

### Prompt 3. Organización de los ensayos experimentales

> Necesitamos realizar ensayos de seguimiento de referencia con perturbaciones y sin perturbaciones utilizando la plataforma Twin-Rotor.
>
> Establece un procedimiento para identificar, almacenar y extraer los registros experimentales generados por la Raspberry Pi, evitando que los datos de diferentes ensayos se mezclen.
>
> Organiza los archivos en carpetas independientes según las condiciones de cada prueba, conservando los datos originales para su posterior procesamiento en MATLAB.

**Propósito:** mantener un registro ordenado de las pruebas experimentales y facilitar la comparación del comportamiento del controlador bajo diferentes condiciones.

### Prompt 4. Documentación del proceso de diseño del controlador

> Recopila todo el trabajo realizado durante el modelado y el diseño del controlador PID, incluyendo los modelos matemáticos utilizados, las simulaciones, los resultados obtenidos, las modificaciones realizadas y las conclusiones de cada etapa.
>
> Genera un documento en formato Markdown que permita proporcionar el contexto técnico del proyecto a otro agente de inteligencia artificial, de manera que pueda continuar el análisis sin repetir el trabajo realizado.

**Propósito:** conservar el contexto técnico del proyecto y facilitar la continuidad del trabajo entre diferentes herramientas de inteligencia artificial.

### Prompt 5. Elaboración del informe técnico

> Utiliza el informe de la Fase 2 para generar una nueva plantilla en Overleaf, manteniendo el orden del documento, las ecuaciones, los resultados experimentales y las referencias bibliográficas.
>
> Revisa también el documento de pendientes e incorpora la información disponible que sea necesaria para completar el informe.
>
> Mantén una redacción técnica, natural y coherente con el estilo utilizado en la Fase 1. No inventes resultados experimentales ni información que no esté respaldada por los documentos del proyecto.

**Propósito:** organizar y mejorar la documentación del proyecto, conservando la información técnica y los resultados obtenidos por el equipo.

## 2. Claude Code

Claude Code se utilizó junto con MATLAB y PlatformIO para apoyar el procesamiento de datos, las simulaciones, el diseño del controlador y el desarrollo del firmware.

### Prompt 1. Simulación en MATLAB y Simulink

Fecha: 2 de noviembre de 2026.

> Reproduce el modelo y el controlador PID de la Fase 1.
>
> Utiliza MATLAB MCP Server para ejecutar los cálculos y crear el modelo en Simulink. Comprueba que MATLAB y Simulink produzcan resultados equivalentes y revisa la diferencia encontrada en el filtro derivativo.
>
> No sobrescribas archivos existentes ni modifiques las ganancias originales sin autorización.

**Propósito:** verificar las simulaciones desarrolladas durante la primera fase del proyecto.

### Prompt 2. Caracterización del MPU6050

Fecha: 25 de noviembre de 2026.

> Analiza los archivos originales de Prueba_01_MPU6050, sin modificarlos.
>
> Genera gráficas del ángulo X relativo, velocidad angular Gx, ruido en reposo e intervalo de muestreo.
>
> Calcula el ruido del sensor utilizando únicamente los segmentos donde la barra estuvo inmovilizada. Comprueba la coherencia entre Gx y la derivada del ángulo, considerando el efecto del filtro complementario.
>
> Distingue claramente los resultados comprobados de las hipótesis pendientes.

**Propósito:** evaluar las mediciones del sensor y verificar su utilidad para el sistema de control.

### Prompt 3. Identificación experimental de la planta

Fecha: 26 de noviembre de 2026.

> Obtén funciones de transferencia numéricas preliminares utilizando los datos experimentales existentes.
>
> Compara modelos de inercia pura, modelos con amortiguamiento y retardo, y modelos que incorporen la constante de tiempo del actuador.
>
> Utiliza los PWM realmente enviados, las condiciones iniciales medidas y Gx corregido como salida dinámica principal. Utiliza también el ángulo para comprobar la coherencia de las simulaciones.
>
> Ajusta con el piloto 1 y valida con el piloto 2. Invierte el procedimiento y evalúa posteriormente el ajuste conjunto.

**Propósito:** identificar un modelo matemático suficientemente representativo para el diseño del controlador PID.

### Prompt 4. Diseño de un PID robusto

Fecha: 26 de noviembre de 2026.

> Diseña un PID que permita posicionar automáticamente la barra en diferentes referencias angulares, sin intervención manual y partiendo de diferentes posiciones iniciales.
>
> Utiliza los modelos B y FC identificados experimentalmente. Utiliza FC como modelo de diseño conservador, verificando simultáneamente B y toda la familia de incertidumbre acordada.
>
> No limites el diseño ni las simulaciones a una referencia de 0°.

**Propósito:** obtener un controlador que funcione ante las variaciones e incertidumbres del modelo de la planta.

### Prompt 5. Mejora del controlador PID

Fecha: 28 de noviembre de 2026.

> Ahora queremos perfeccionar el asentamiento sin perder la estabilidad, precisión ni autoridad conseguida.
>
> Analiza los datos existentes, especialmente el error persistente en referencias positivas, la interacción entre la integral y la compensación de fricción, la conveniencia de aumentar Ki y el margen de actuación disponible.
>
> Determina si existe una modificación mínima que permita cumplir el asentamiento de 15 segundos en ambos sentidos, sin perjudicar la estabilidad.

**Propósito:** mejorar el desempeño experimental del controlador sin modificar la estructura mecánica de la planta.

## Alcance del uso de inteligencia artificial

Las herramientas de inteligencia artificial se utilizaron como apoyo para el desarrollo de programas, el procesamiento de datos experimentales, la simulación de modelos matemáticos y la evaluación de alternativas de control.

La construcción de la planta, las conexiones eléctricas, las pruebas físicas y la adquisición de las mediciones experimentales fueron realizadas por los integrantes del equipo.

Las propuestas de modificación del controlador se evaluaron mediante simulaciones y pruebas sobre la planta física, considerando las limitaciones de los actuadores y las condiciones reales de funcionamiento.

Este documento contiene una selección de las instrucciones utilizadas y no constituye un registro completo de las interacciones con las herramientas de inteligencia artificial.
