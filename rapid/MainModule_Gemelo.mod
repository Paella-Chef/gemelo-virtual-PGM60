MODULE MainModule
    !=====================================================================
    ! VERSION GEMELO VIRTUAL (RobotStudio) - generada a partir de
    ! "proyecto final.txt". Cambios respecto al programa del robot real:
    !  - SIMULACION = TRUE: las esperas de sensores de la cinta tienen
    !    tiempo maximo (si nadie activa la entrada, se continua con aviso).
    !  - Dos salidas extra (doSimNuevaPieza / doSimRecogerPieza) para que la
    !    logica de la estacion cree/retire piezas en el surtidor.
    !  - Las posiciones pPale0, pPale1 y psurtidor son las del robot real; el
    !    pale virtual se ha colocado en la planta para que coincida con ellas.
    !  Para el robot real: poner SIMULACION := FALSE (o usar el original).
    !=====================================================================
    CONST bool SIMULACION := TRUE;
    !=====================================================================
    ! CICLO
    !  1. Llega el pale vacio.
    !  2. MONTAR: coge cada pieza del surtidor (salida en L) y la coloca en
    !     el pale siguiendo la figura (la que antes se hacia en el tapiz).
    !  3. Se suelta el pale, da la vuelta y vuelve al mismo punto.
    !  4. DESMONTAR: de arriba abajo, coge cada pieza del pale girandola
    !     15 grados sobre una arista inferior, la levanta y la devuelve al
    !     surtidor (entrada en L).
    !  5. Se suelta el pale vacio.
    ! Todo con la herramienta tPinza60.
    !=====================================================================

    PERS tooldata tPinza60 := [TRUE, [[0, 0, 0], [0.866025, 0, 0, 0.5]],
                        [0.001, [0, 0, 0.001],[1, 0, 0, 0], 0, 0, 0]];

    ! TCP en la arista inferior de la pieza agarrada (se calcula en Inicializar)
    PERS tooldata tPivote := [TRUE, [[-13.7265, 7.92499, 87.2], [0.866025, 0, 0, 0.5]],
                        [0.001, [0, 0, 0.001],[1, 0, 0, 0], 0, 0, 0]];


    ! ---------- PUNTOS (grabados con tPinza60) ----------
    ! pPale0: pieza en columna 0, fila 0, nivel 0 de la figura, sobre el pale
    CONST robtarget pPale0 := [[126.24,317.90,699.14],[0.969096,0.000582726,0.000119903,0.246684],[0,0,-1,1],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];
    CONST robtarget pPale1 := [[126.83,317.70,698.93],[0.715896,0.000372444,0.000170771,0.698207],[0,0,-1,1],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    ! psurtidor: pinza cerrando sobre la pieza dentro del surtidor
    CONST robtarget psurtidor := [[435.90,-246.48,597.71],[0.883548,0.000950068,0.468339,-0.000503999],[-1,-1,-1,1],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];
    !CONST robtarget ppresurtidor := [[426.08,-6.11,565.30],[0.883515,0.00100947,0.468402,-0.000473623],[-1,-1,-1,1],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    ! ---------- PARAMETROS GENERALES ----------
    CONST num PASO := 16;        ! distancia entre tetones Duplo (mm)
    CONST num hPieza := 19.2;    ! altura de un ladrillo Duplo (mm)
    CONST num zArriba := 50;     ! altura de aproximacion sobre cada pieza (mm)
    CONST num zOffsetCoger := 1;
    CONST num zApriete := 0;     ! mm extra al soltar en el pale (1-2 si no encajan)
    CONST num tPinza := 0.5;       ! espera de la pinza (s)
    CONST num sZ := -1;          ! sentido de "arriba" en la Z de la base
                                 ! (en este robot la Z de la base apunta hacia abajo)

    ! Sentido de los ejes de la cuadricula del pale (+1 / -1)
    CONST num sCol := 1;
    CONST num sFila := 1;


    ! ---------- SURTIDOR (movimiento en L, ejes de tPinza60) ----------
    CONST num zAproxSurt := 50;  
    CONST num zSurt := 17;       
    CONST num xSurt := 50;       
    CONST num ySurt := 0;        

    ! ---------- EXTRACCION GIRANDO SOBRE UNA ARISTA ----------
    CONST num rAristaY := 15.85;
    CONST num rAngGiro := 10;    
   
    CONST num rLargoPinza := 68; 
    CONST num FIG{8,3} := [[0,0,0],
                           [2,0,0],
                           [1,0,1],
                           [-1,0,1],
                           [3,0,1],
                           [0,0,2],
                           [2,0,2],
                           [1,0,3]];

    VAR clock reloj;

    PROC main()
        Inicializar;
        WHILE TRUE DO
            ! liberar pale inicio con aguja***
            EsperarPale;
            ClkReset reloj;
            ClkStart reloj;
            Montar;
            ClkStop reloj;
            TPWrite "Montaje (s): "\Num:=ClkRead(reloj);
            LiberarPale;

            ! --- El pale vuelve: desmontaje ---
            EsperarPale;
            ClkReset reloj;
            ClkStart reloj;
            Desmontar;
            ClkStop reloj;
            TPWrite "Desmontaje (s): "\Num:=ClkRead(reloj);
            LiberarPale;
            ! mover la aguja ***
        ENDWHILE
    ENDPROC

    FUNC robtarget PosPale(num i)
        VAR num dCol;
        VAR num dFila;
        dCol := sCol * FIG{i,1} * PASO;
        dFila := sFila * FIG{i,2} * PASO;
        RETURN Offs(pPale1, dFila, dCol, sZ * FIG{i,3} * hPieza);
    ENDFUNC

    FUNC robtarget Encima(robtarget p, num dz)
        RETURN RelTool(p, 0, 0, -dz);
    ENDFUNC

    PROC Montar()
        FOR i FROM 1 TO Dim(FIG,1) DO
            CogerSurtidor;
            DejarPale PosPale(i), zApriete;
        ENDFOR
    ENDPROC

    PROC Desmontar()
        ! Orden inverso: de la cima a la base
        FOR i FROM Dim(FIG,1) TO 1 STEP -1 DO
            CogerPaleGirando PosPale(i);
            DejarSurtidor;
        ENDFOR
    ENDPROC


    PROC CogerSurtidor()
        MoveJ Encima(psurtidor, zAproxSurt), v5000, z20, tPinza60;
        MoveL psurtidor, v50, fine, tPinza60;
        CerrarPinza;
        MoveL RelTool(psurtidor, 0, 0, -zSurt), v50, fine, tPinza60;
        MoveL RelTool(psurtidor, -xSurt, ySurt, -zSurt), v50, fine, tPinza60;
        ! Gemelo: reponer una pieza nueva en la salida del surtidor
        IF SIMULACION PulseDO \PLength:=0.2, doSimNuevaPieza;
    ENDPROC

    ! Mismo camino al reves
    PROC DejarSurtidor()
        MoveJ RelTool(psurtidor, -xSurt, ySurt, -zSurt), v5000, fine, tPinza60;
        MoveL RelTool(psurtidor, 0, 0, -zSurt), v50, fine, tPinza60;
        MoveL RelTool(psurtidor, 1, 0, 0), v50, fine, tPinza60;
        AbrirPinza;
        ! Gemelo: la pieza devuelta "entra" en el almacen del surtidor
        IF SIMULACION PulseDO \PLength:=0.2, doSimRecogerPieza;
        MoveL Encima(psurtidor, zAproxSurt), v200, fine, tPinza60;
    ENDPROC

    !=====================================================================
    ! PALE
    !=====================================================================
    ! La pinza llega siempre abierta
    PROC DejarPale(robtarget p, num apriete)
        MoveJ Encima(p, zArriba), v5000, z20, tPinza60;
        MoveL Encima(p, -apriete), v50, fine, tPinza60;
        AbrirPinza;
        MoveL Encima(p, zArriba), v100, fine, tPinza60;
    ENDPROC

    ! Agarra la pieza, la gira rAngGiro sobre la arista elegida y la levanta
    PROC CogerPaleGirando(robtarget p)
        VAR robtarget pArista;
        VAR robtarget pGiro;
        VAR num ang;

        MoveJ Encima(p, zArriba), v5000, z20, tPinza60;
        MoveL Encima(p, zOffsetCoger), v50, fine, tPinza60;
        CerrarPinza;

        ! Misma postura, expresada con el TCP en la arista
        pArista := CRobT(\Tool:=tPivote \WObj:=wobj0);

        pGiro := RelTool(pArista, 0, 0, 0 \Rx:=rAngGiro);

        MoveL pGiro, v20, fine, tPivote;
                
        ! Levantar en vertical
        MoveL Offs(pGiro, 0, 0, sZ * zArriba), v200, fine, tPivote;
    ENDPROC


    PROC Inicializar()
        tPivote := tPinza60;
        tPivote.tframe.trans := PoseVect(tPinza60.tframe, [0, rAristaY, rLargoPinza + hPieza]);
        ! mover aguja abierta ***
        BajarLOC;
        CerrarPSTOP;
        AbrirSTOP;
        AbrirPinza;
        MoveJ Encima(psurtidor, zArriba), v5000, fine, tPinza60;
        ! Gemelo: primera pieza en la salida del surtidor
        IF SIMULACION PulseDO \PLength:=0.2, doSimNuevaPieza;
    ENDPROC

    PROC EsperarPale()
        EsperarDI I_S2_PSTOP, 1;
        CerrarSTOP;
        AbrirPSTOP;
        WaitTime 1;
        CerrarPSTOP;
        EsperarDI I_S2_STOP, 1;
        WaitTime 1;
        SubirLOC;
        WaitTime 1;
    ENDPROC

    PROC LiberarPale()
        BajarLOC;
        WaitTime 1;
        AbrirSTOP;
        WaitTime 2;
    ENDPROC

    PROC AbrirPinza()
        WaitTime tPinza;
        Reset O_ROBOT2_P2;
        Set O_ROBOT2_P1;
        WaitTime tPinza;
    ENDPROC

    PROC CerrarPinza()
        WaitTime tPinza;
        Reset O_ROBOT2_P1;
        Set O_ROBOT2_P2;
        WaitTime tPinza;
    ENDPROC

    PROC CerrarPSTOP()
        Reset O_S2_PSTOP_OFF;
        Set O_S2_PSTOP_ON;
    ENDPROC

    PROC AbrirPSTOP()
        Reset O_S2_PSTOP_ON;
        Set O_S2_PSTOP_OFF;
    ENDPROC

    PROC CerrarSTOP()
        Reset O_S2_STOP_OFF;
        Set O_S2_STOP_ON;
    ENDPROC

    PROC AbrirSTOP()
        Reset O_S2_STOP_ON;
        Set O_S2_STOP_OFF;
    ENDPROC

    PROC SubirLOC()
        Reset O_S2_LOC_DOWN;
        Set O_S2_LOC_UP;
    ENDPROC

    PROC BajarLOC()
        Reset O_S2_LOC_UP;
        Set O_S2_LOC_DOWN;
    ENDPROC
    
    PROC estructura()
    CONST num FIG{8,3} := [[0,0,0],
                           [2,0,0],
                           [1,0,1],
                           [-1,0,1],
                           [3,0,1],
                           [0,0,2],
                           [2,0,2],
                           [1,0,3]];
    ENDPROC
    
    PROC estructura1()
    CONST num FIG{2,3} := [[0,0,0],
                           [0,0,1]];
    ENDPROC

    ! Espera de entrada con tiempo maximo en simulacion
    PROC EsperarDI(VAR signaldi senal, dionum valor)
        VAR bool bTimeout;
        IF SIMULACION THEN
            WaitDI senal, valor \MaxTime:=10 \TimeFlag:=bTimeout;
            IF bTimeout TPWrite "SIM: entrada no activada en 10 s, se continua";
        ELSE
            WaitDI senal, valor;
        ENDIF
    ENDPROC

ENDMODULE
