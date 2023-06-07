# Actividad 5 landmarks 
Dana Marian Rivera Oropeza - A00830027

Iniciamos definiendo los valores del "robot" que va a trazar las trayectorias, dándole valores al radio y base de las llantas.

``` matlab
R = 0.1;                
L = 0.5;                
dd = DifferentialDrive(R,L);
```
Definimos los valores del tiempo de simulación, a través del vector de tiempo y el número de muestras que se generan, se declara la posición inicial y en un vector definimos los puntos por los que tiene que atravesar, de igual manera iniciamos el visualizador.

``` matlab
sampleTime = 0.1;              
tVec = 0:sampleTime:90;         
initPose = [5;1;0];

pose = zeros(3,numel(tVec));    
pose(:,1) = initPose;

waypoints = [5,1; 3,3; 3,5; 5,7; 7,7 ; 8,6; 7,5; 6,6; 7,5; 8,5; 7,5; 8,6; 10,9; 8,11; 6,11; 4,9; 10,9; 8,6; 9,5; 9,3; 7,1; 5,1];

viz = Visualizer2D;
viz.hasWaypoints = true;
```

Inicializamos los controladores de vista (visión hacia enfrente), velocidad lineal y velocidad angular, estos valores se modifican para cada uno de los ejemplos por la distancia entre cada uno de los puntos que debe recorrer para generar la trayectoria.

``` matlab
controller = controllerPurePursuit;
controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.45;
controller.DesiredLinearVelocity = 0.55;
controller.MaxAngularVelocity = 2.2;
```

Iiniciamos el loop de la simulación para poder visualizar el recorrido.

``` matlab 
close all
r = rateControl(1/sampleTime);
for idx = 2:numel(tVec) 
    [vRef,wRef] = controller(pose(:,idx-1));
    [wL,wR] = inverseKinematics(dd,vRef,wRef);
    
    [v,w] = forwardKinematics(dd,wL,wR);
    velB = [v;0;w]; % Body velocities [vx;vy;w]
    vel = bodyToWorld(velB,pose(:,idx-1));  % Convert from body to world
    
    pose(:,idx) = pose(:,idx-1) + vel*sampleTime; 
    
    viz(pose(:,idx),waypoints)
    waitfor(r);
end
```
## Resultados

### Cereza
![image](https://github.com/DanaRiva/Actividad-5-landmarks/assets/100874942/dfe347aa-2e5d-4ac3-8317-4cfbf8404794)

### Flor
![image](https://github.com/DanaRiva/Actividad-5-landmarks/assets/100874942/6250608b-70ab-4ef8-a7f7-80f284a5f910)

### Perro
![image](https://github.com/DanaRiva/Actividad-5-landmarks/assets/100874942/b37a03fe-d87c-4ca1-8073-10e2fc6412d1)

