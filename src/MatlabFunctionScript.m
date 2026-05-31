% Generate the matlab functions for fk3001
usr = 'connor'
r = Robot();
syms t1 t2 t3 t4;
dhTable = [ t1,10.25,0,-(pi/2);
            t2+deg2rad(-79.38),0,130.23,0;
            t3+deg2rad(79.38),0,124,0;
            t4, 0, 133.4,0];

T0_1 = [0,86.076,0,0];
T0_1 = r.dh2mat(T0_1);

path = strcat(strcat('/home/', usr), '/rbe3001/RBE3001_A24_Team_21/src');
full_path = fullfile(path, 'symDhTable.m');

symDhTable = r.dh2fk(dhTable, T0_1);
matlabFunction(symDhTable, 'File', full_path);
