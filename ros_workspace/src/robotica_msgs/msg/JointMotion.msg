# Estado cinemático de todas las articulaciones del brazo en un mismo instante.
# Los arrays son paralelos: el índice i de cada uno corresponde a joint_names[i].

# Marca de tiempo de la muestra (la misma que se guarda en el CSV).
std_msgs/Header header

# Trayectoria en ejecución: "joint", "lineal" o "circular".
string trajectory

string[] joint_names
float64[] positions_rad
float64[] velocities_rad_s
float64[] accelerations_rad_s2

# float64 no admite valores nulos: cuando la velocidad o la aceleración todavía
# no se pueden calcular se publica 0.0 y el flag correspondiente vale false.
bool[] velocity_valid
bool[] acceleration_valid
