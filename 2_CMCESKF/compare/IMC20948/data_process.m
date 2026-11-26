
clear all
fileID = fopen('Data4.dat');
data = fread(fileID);
fclose(fileID);

len=length(data);
num=0;
for i=1:len-48
    if(data(i)==173&&data(i+1)==239&&data(i+2)==255&&data(i+3)==238)
        ind=i;   
        num=num+1;
        % acc 
        for k=1:11
        ind=ind+4;
        temp=data(ind)+data(ind+1)*256+data(ind+2)*256^2+data(ind+3)*256^3;
            if(k==1)
            Data(num,k)= temp;   
            else
            temp_f=typecast(uint32(temp),'single');
            Data(num,k)=temp_f;
            end
        end  
    end
end

Data(1,:)=[];

IMU.t=Data(:,1);
IMU.ACC=Data(:,2:4);
IMU.GYRO=Data(:,5:7);
IMU.Q=Data(:,8:end);

save IMU08.mat IMU
