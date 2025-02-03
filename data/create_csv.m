load('TC_trq2.mat');
csvwrite('stfTable.csv', LongStf);
csvwrite('FxTable.csv', FX2);
csvwrite('slipRatio.csv', SrVector);
csvwrite('Fz.csv', FzVector);