import streamlit as st
import numpy as np
import matplotlib.pyplot as plt
from math import atan2, sqrt, cos, sin, pi

st.set_page_config(layout='wide', page_title="Robot 2GDL - Examen 1")

l1 = 0.12
l2 = 0.12
herramienta = 0.02
rMax = l1 + l2 + herramienta

t0 = 0.0
tf = 20.0
N = 401

if 'x_Actual' not in st.session_state:
    st.session_state.x_Actual = 0.14
if 'y_Actual' not in st.session_state:
    st.session_state.y_Actual = 0.14

def polinomioQuinticoCoef (s0, sf, tf):
    a0 = s0
    a1 = 0.0
    a2 = 0.0
    a3 = 10 * (sf - s0) / tf ** 3
    a4 = -15 * (sf - s0) / tf ** 4
    a5 = 6 * (sf - s0) / tf ** 5
    return np.array([a0, a1, a2, a3, a4, a5])

def evaluarPolinomios(coef, t):
    a0, a1, a2, a3, a4, a5 = coef
    return a0 + a1 * t + a2 * t ** 2 + a3 * t ** 3 + a4 * t ** 4 + a5 * t ** 5

def ci2es (x, y, codo_arriba = True): 
    r = np.hypot(x, y)
    cosQ2 = (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    cosQ2 = max(-1.0, min (1.0, cosQ2))
    sin2 = max (0.0, 1.0 - cosQ2 * cosQ2)
    sinQ2 = sqrt(sin2)
    if not codo_arriba:
        sinQ2 = -sinQ2
    q2 = atan2(sinQ2, cosQ2)
    q1 = atan2(y, x) - atan2(l2 * sinQ2, l1 + l2 * cosQ2)
    return q1, q2

def alcanzable(x, y):
    r = np.hypot(x, y)
    return r <= rMax

st.title("Robot 2GDL - Cruz Garcia Sebastian Sinhue - Examen 1")

with st.sidebar:
    st.header("Controles")
    xD = st.number_input("x_D (m)", value = 0.10, format = "%.3f", step = 0.01)
    yD = st.number_input("y_D (m)", value = 0.10, format= "%.3f", step = 0.01)
    elecCodo = st.selectbox("Configuracion de codo", ["Codo arriba (por defecto)", "Codo abajo"])
    codoArriba = True if elecCodo.startswith("Codo arriba") else False
    if st.button("Mover a (0.14, 0.14)"):
        xD = 0.14
        yD = 0.14
        st.rerun()
    
    st.divider()
    st.subheader("Parametros Claves")
    
    st.metric(label="Alcance Maximo", value=f"{rMax * 100: .1f} cm")
    st.metric(label="Tiempo de trayectoria", value=f"{t0} s -> {tf} s")

    with st.container(border=True):
        st.markdown("Detalles del robot")
        st.markdown(f"L1: `{l1 * 100: .1f} cm`" )
        st.markdown(f"L2: `{l2 * 100: .1f} cm`")
        st.markdown(f"Pinza: `{herramienta * 100: .1f} cm`")

if not alcanzable (xD, yD):
    st.error ("El punto xD y yD estan fuera del area de trabajo")
    st.stop

coef_x = polinomioQuinticoCoef(st.session_state.x_Actual, xD, tf)
coef_y = polinomioQuinticoCoef(st.session_state.y_Actual, yD, tf)

t = np.linspace(t0, tf, N)
xS = evaluarPolinomios(coef_x, t)
yS = evaluarPolinomios(coef_y, t)

# Cinematica inversa punto a punto para obtener
q1S = np.zeros_like(t)
q2S = np.zeros_like(t)
mascaraDeValidez = np.ones_like(t, dtype=bool)
for i, (xx, yy) in enumerate (zip(xS, yS)):
    r = np.hypot(xx, yy)
    if r > (l1 + l2 + herramienta):
        mascaraDeValidez[i] = False
        q1S[i] = np.nan
        q2S[i] = np.nan
    else: 
        q1S[i], q2S[i] = ci2es(xx, yy, codo_arriba=codoArriba)

q1S_vel = np.gradient(np.nan_to_num(q1S), t)
q2S_vel = np.gradient(np.nan_to_num(q2S), t)
q1S_acc = np.gradient(q1S_vel, t)
q2S_acc = np.gradient(q2S_vel, t)
    
col1, col2 = st.columns([1.2, 1])

with col1:
    st.subheader("Vista de XY (plano cartesiano)")
    fig, aX = plt.subplots(figsize = (5, 5))

#Circulo de alcance
    circulo = plt.Circle((0, 0), rMax, color='lightgray', fill=False, linestyle=':', alpha=0.7, label="Alcance Maximo") 
    aX.add_artist(circulo)
#Punteado
    aX.plot(xS, yS, linestyle="-.", linewidth=1.5, color='gray', label="Trayectoria Cartesiana")
    aX.plot(xS[0], yS[0], 'o', color='green', markersize=8, label="Inicio")
    aX.plot(xS[-1], yS[-1], 'X', color='red', markersize=10, label="Meta")
    
    ultima_posicion_idx = np.where(mascaraDeValidez) [0][-1] if np.any(mascaraDeValidez) else 0

    q1F = q1S[ultima_posicion_idx]
    q2F = q2S[ultima_posicion_idx]

#Dibujar eslabones
    x0, y0 = 0, 0
    x1 = l1 * cos(q1F)
    y1 = l1 * sin(q1F)
    x2 = x1 + l2 * cos(q1F + q2F) 
    y2 = y1 + l2 * sin(q1F + q2F)

    aX.plot([x0, x1], [y0, y1], 'o-', color='orange', linewidth=4, label="Eslabon 1")
    aX.plot([x1, x2], [y1, y2], 'o-', color='teal', linewidth=4, label="Eslabon 2")
    aX.plot(x0, y0, 'ko', markersize=8, label="Origen")
    
    xT = x2 + herramienta * cos(q1F + q2F)
    yT = y2 + herramienta * sin(q1F + q2F)
    aX.plot([x2, xT], [y2, yT], linewidth=6, color='darkgreen', label='Pinza/Herramienta')

#Limites
    m = (l1 + l2 + herramienta) * 1.1
    aX.set_xlim (-m, m)
    aX.set_ylim (-m, m)
    aX.set_aspect('equal')
    aX.grid(True)
    aX.set_xlabel('x [m]')
    aX.set_ylabel('y [m]')
    aX.legend(loc='upper left', bbox_to_anchor=(1.02, 1), borderaxespad=0.)
    st.pyplot(fig)

with col2: 
    
    tab1, tab2, tab3 = st.tabs(["Posición Articular", "Velocidad", "Aceleración"])

    with tab1:
        st.subheader("Trayectorias articulares q1(t), q2(t)")
        fig2, aX2 = plt.subplots(2, 1, figsize=(6, 6), sharex=True)
        aX2[0].plot(t, np.degrees(q1S), label='q1 [deg]')
        aX2[0].set_ylabel('q1 [deg]')
        aX2[0].grid(True)
        aX2[1].plot(t, np.degrees(q2S), label='q2 [deg]')
        aX2[1].set_ylabel('q2 [deg]')
        aX2[1].set_xlabel('t [s]')
        aX2[1].grid(True)
        st.pyplot(fig2)
    
    with tab2:
        st.subheader("Velocidades Articulares q1'(t), q2'(t)")
        fig3, aX3 = plt.subplots(2, 1, figsize=(6, 6), sharex=True)
        aX3[0].plot(t, np.degrees(q1S_vel), label="q1_vel [deg/s]", color='c')
        aX3[0].set_ylabel("q1_vel [deg/s]")
        aX3[0].grid(True)
        aX3[1].plot(t, np.degrees(q2S_vel), label="q2_vel [deg/s]", color='m')
        aX3[1].set_ylabel("q2_vel [deg/s]")
        aX3[1].set_xlabel("t [s]")
        aX3[1].grid(True)
        st.pyplot(fig3)

    with tab3:
        st.subheader("Aceleraciones Articulares q1''(t), q2''(t)")
        fig4, aX4 = plt.subplots(2, 1, figsize=(6, 6), sharex=True)
        aX4[0].plot(t, np.degrees(q1S_acc), label="q1_acc [deg/s^2]", color='c')
        aX4[0].set_ylabel("q1_acc [deg/s^2]")
        aX4[0].grid(True)
        aX4[1].plot(t, np.degrees(q2S_acc), label="q2_acc [deg/s^2]", color='m')
        aX4[1].set_ylabel("q2_acc [deg/s^2]")
        aX4[1].set_xlabel("t [s]")
        aX4[1].grid(True)
        st.pyplot(fig4)


st.subheader('Informacion de la Trayectoria')
with st.container(border=True):
    st.markdown(f"Posicion incial (xI, yI): `({st.session_state.x_Actual: .2f} m, {st.session_state.y_Actual: .2f} m)`")
    st.markdown(f"Posicion objetivo (xD, yD): `({xD: .2f} m, {yD: .2f} m)`")

st.markdown("Valores numericos")
import pandas as pd
indices = [0, len(t) // 4, len(t) // 2, 3 * len(t) // 4, len(t) - 1]
dF = pd.DataFrame({
    "t(s)": t[indices],
    "x(t)": xS[indices],
    "y(t)": yS[indices],
    "q1(deg)": np.degrees(q1S[indices]),
    "q2(deg)": np.degrees(q2S[indices])
})

st.dataframe(dF)

st.session_state.x_Actual = xD
st.session_state.y_Actual = yD