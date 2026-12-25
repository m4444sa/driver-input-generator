# Driver Input Generator – Drumska Strela

Python alat za automatsko generisanje komandi vozača na osnovu
geometrije staze, namenjen testiranju Torque Vectoring algoritama
u MATLAB/Simulink okruženju.

## 1. Princip rada

Generator na osnovu X i Y koordinata srednje linije staze određuje:

- Zakrivljenost putanje
- Ugao zakretanja točkova
- Ugao volana
- Referentnu brzinu vozila
- Položaj pedale gasa i kočnice

Dobijeni signali se prevode u vremenski domen i eksportuju
u MATLAB.

## 2. Matematički model

### 2.1. Zakrivljenost putanje

Koordinate staze se interpoliraju pomoću Cubic Spline interpolacije.
Zakrivljenost putanje računa se preko prvog i drugog izvoda koordinata.

$$
\kappa = \frac{x'y''-y'x''}{(x'^2+y'^2)^{3/2}}
$$

$$
|\kappa|=\frac{1}{R}
$$

- $\kappa$ — zakrivljenost putanje [1/m]
- $R$ — radijus krivine [m]

Pozitivna zakrivljenost označava levu krivinu, negativna desnu,
dok nulta zakrivljenost predstavlja pravac.

### 2.2. Ugao zakretanja točkova

Na osnovu kinematičkog Bicycle modela važi:

$$
\tan(\delta)=L\kappa
$$

$$
\boxed{\delta=\arctan(L\kappa)}
$$

- $\delta$ — ekvivalentni ugao zakretanja prednjih točkova [rad]
- $L$ — međuosovinsko rastojanje [m]
- $\kappa$ — zakrivljenost putanje [1/m]

### 2.3. Ugao volana

Ugao volana određuje se pomoću prenosnog odnosa upravljačkog sistema.

$$
\delta_{volan}=i_s\cdot\delta
$$

- $\delta_{volan}$ — ugao volana
- $i_s$ — prenosni odnos upravljačkog sistema

### 2.4. Maksimalna brzina u krivini

Bočno ubrzanje vozila određeno je izrazom:

$$
a_y=\frac{v^2}{R}=v^2|\kappa|
$$

Maksimalno raspoloživo bočno ubrzanje aproksimira se izrazom:

$$
a_{y,max}=\mu g
$$

Odatle se dobija maksimalna dozvoljena brzina duž putanje:

$$
v_{lim}=\min\left(v_{max},\sqrt{\frac{\mu g}{|\kappa|}}\right)
$$

- $\mu$ — efektivni koeficijent trenja
- $g$ — gravitaciono ubrzanje (9.81 m/s²)
- $v_{max}$ — maksimalna brzina vozila [m/s]

Na pravcu se primenjuje ograničenje maksimalne brzine vozila.

### 2.5. Generisanje profila brzine

Profil brzine određuje se pomoću dva prolaska kroz putanju.

**Forward pass — ograničenje ubrzanja**

$$
v_{i+1}=\min\left(v_{i+1},\sqrt{v_i^2+2a_{max}\Delta s}\right)
$$

**Backward pass — ograničenje kočenja**

$$
v_i=\min\left(v_i,\sqrt{v_{i+1}^2+2a_{brake}\Delta s}\right)
$$

- $a_{max}$ — maksimalno ubrzanje [m/s²]
- $a_{brake}$ — maksimalni intenzitet usporenja [m/s²]
- $\Delta s$ — rastojanje između susednih tačaka [m]

Na ovaj način određuje se kada vozilo treba da ubrzava
i kada treba da započne kočenje pre ulaska u krivinu.

### 2.6. Generisanje komandi gasa i kočnice

Potrebno longitudinalno ubrzanje računa se iz profila brzine.

$$
a_x=\frac{v_{i+1}^2-v_i^2}{2\Delta s}
$$

Komanda gasa:

$$
Throttle=\min\left(1,\max\left(0,\frac{a_x}{a_{max}}\right)\right)
$$

Komanda kočnice:

$$
Brake=\min\left(1,\max\left(0,\frac{-a_x}{a_{brake}}\right)\right)
$$

Obe komande su normalizovane u opsegu [0,1] i ne mogu
biti istovremeno aktivne.

### 2.7. Prelazak u vremenski domen

Vreme potrebno za prelazak između dve susedne tačke računa se kao:

$$
\Delta t=\frac{2\Delta s}{v_i+v_{i+1}}
$$

$$
t_{i+1}=t_i+\Delta t
$$

Signali se zatim uzorkuju sa vremenskim korakom od 0.01 s
(100 Hz), uz uključivanje krajnjeg trenutka vožnje.

## 3. Parametri modela

| Parametar | Oznaka | Podrazumevana vrednost |
|---|---|---|
| Međuosovinsko rastojanje | L | 1.6 m |
| Prenosni odnos upravljača | i_s | 5 |
| Koeficijent trenja | μ | 1.2 |
| Maksimalna brzina | v_max | 30 m/s |
| Maksimalno ubrzanje | a_max | 4 m/s² |
| Maksimalno usporenje | a_brake | 7 m/s² |
| Prostorna rezolucija | Δs | 0.1 m |
| Vremenski korak | Δt | 0.01 s |

Parametri predstavljaju početne vrednosti za razvoj i testiranje
i zahtevaju kalibraciju prema karakteristikama vozila.

## 4. Dostupne staze

- Acceleration – 75 m
- Skidpad
- Slalom
- Oval

Moguće je učitati proizvoljnu stazu u CSV formatu sa X i Y
koordinatama izraženim u metrima.

## 5. Pokretanje programa

Instalacija potrebnih biblioteka:

```bash
pip install -r requirements.txt
```

Primer pokretanja za Skidpad:

```bash
python driver.py tracks/skidpad.csv --open --end 0
```

## 6. Izlazni fajlovi

| Fajl | Opis |
|---|---|
| driver_inputs.mat | Numerički podaci za MATLAB |
| driver_inputs.m | Generisanje timeseries signala |
| driver_inputs.csv | Tabelarni prikaz rezultata |
| driver_inputs.png | Grafikoni komandi vozača |
| track_profile.png | Putanja i referentna brzina |

## 7. Integracija sa Simulinkom

Pokretanjem driver_inputs.m generišu se sledeće promenljive
u MATLAB Workspace-u.

| Promenljiva | Opis | Jedinica |
|---|---|---|
| driverSteering | Ugao volana | deg |
| driverSteeringRad | Ugao volana | rad |
| driverThrottle | Komanda gasa | 0–1 |
| driverBrake | Komanda kočnice | 0–1 |
| driverStopTime | Trajanje simulacije | s |

Signali se učitavaju pomoću From Workspace blokova.
Potrebno je proveriti jedinice upravljačkog sistema i implementirati
konverziju komandi pedala u momente na točkovima.

## 8. Ograničenja i dalji razvoj

Trenutna verzija predstavlja Open-Loop Driver Model.
Komande vozača generišu se unapred, bez povratne sprege
sa modelom vozila.

Referentna brzina predstavlja planiranu brzinu.
Stvarna brzina zavisi od dinamike vozila.
Pri nultom zahtevanom ubrzanju obe pedale su neaktivne,
jer otpori kretanja još nisu modelovani u generatoru.

Planirana unapređenja:

- Kalibracija parametara prema stvarnom vozilu
- Implementacija Friction Circle modela
- Uključivanje aerodinamičkih otpora
- Kalibracija karakteristika pedala
- Integracija Torque Vectoring algoritma
- Razvoj Closed-Loop Driver modela
