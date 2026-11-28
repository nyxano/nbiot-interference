clear all;
close all;

% konfiguracja sygnału NB-IoT
ngen = NBIoTDownlinkWaveformGenerator;
ngen.Config.OperationMode = 'Inband-SamePCI';
ngen.Config.NCellID = 0;
ngen.Config.TotSubframes = 10;
ngen.Config.NBRefP = 1;
[~, resourceGrid, ~] = ngen.generateWaveform();
re_NPBCH_grid = resourceGrid(:, 1:14);

% dla MIB
enb = ngen.Config;
enb.NNCellID = 0;
enb.NBRefP = 1;
enb.NBULSubcarrierSpacing = '15kHz';

% maska do uzyskania indeksów RE NPBCH
nrs_indices = lteNRSIndices(enb, 0);
nrs_mask = false(size(re_NPBCH_grid));
nrs_mask(nrs_indices) = true;
data_indices = find(re_NPBCH_grid ~= 0 & ~nrs_mask);
all_indices = find(re_NPBCH_grid ~= 0);
re_NPBCH_grid(all_indices) = 0.99* exp(1i * angle(re_NPBCH_grid(all_indices)));
default_value_of_ind_NPBCH = re_NPBCH_grid(data_indices);

% ustawienie symulacji
rng('shuffle');
num_simulations = 1000;
SNR_dB_values = [-5, 0, 10, 15, 20];
%SNR_dB_values = 15; %- wariant wykorzystywany do otrzymania rezultatów tylko
%dla jednej wartości SNR
phase_diff_value = pi/64:pi/8:pi/2;
num_RE = length(data_indices);

% config kanału: 'off', 'EPA', 'ETU'
channel_type = 'EPA';

% Parametry kanału EPA oraz ETU:
if strcmp(channel_type, 'EPA')
    pathDelays = [0 30 70 90 110 190 410]*1e-9; %sekundy
    pathPowers = [0.0 -1.0 -2.0 -3.0 -8.0 -17.2 -20.8]; %dB
    maxDoppler = 5; %Hz
elseif strcmp(channel_type, 'ETU')
    pathDelays = [0 50 120 200 230 500 1600 2300 5000]*1e-9; %sekundy
    pathPowers = [-1.0 -1.0 -1.0 0.0 0.0 0.0 -3.0 -5.0 -7.0]; %dB
    maxDoppler = 1;% Hz
end
% konfiguracja do struktury dot. funkcji zwiazanych z MOD/DEMOD OFDM
enb_ofdm.NDLRB        = 6;
enb_ofdm.CellRefP     = 1;
enb_ofdm.CyclicPrefix = 'Normal';
enb_ofdm.DuplexMode   = 'FDD';
enb_ofdm.NSubframe    = 0;
% wymóg NDLRB min 6 takze uwzględniamy jedynie 1 NDLRB dla NB IoT natomaist
% trzeba go umiejscowic na srodku view spektograma ~31 podnośna 
sc_offset = (6*12 - 12)/2 + 1;   
full_grid = zeros(6*12, 14);
full_grid(sc_offset : sc_offset+11, :) = re_NPBCH_grid;

% pętla glowna
for snr_idx = 1:length(SNR_dB_values)
    SNR_dB = SNR_dB_values(snr_idx);
    
    fprintf('\n Symulacja dla SNR = %d dB\n\n', SNR_dB);
    figure('Name', sprintf('SNR = %d dB', SNR_dB), 'Position', [50, 50, 1600, 1200]);
    
    num_phases = length(phase_diff_value);

    bler_correct_array = zeros(1, num_phases);
    bler_flawed_array = zeros(1, num_phases);
    phase_deg_array = zeros(1, num_phases);

    rows = ceil(sqrt(num_phases));
    cols = ceil(num_phases / rows);

    for phase_idx = 1:num_phases
        phase_error_rad = phase_diff_value(phase_idx);
        phase_error_deg = rad2deg(phase_error_rad);
        
        fprintf('Błąd fazy: %.2f° (%.4f rad)\n', phase_error_deg, phase_error_rad);
        
        plot_iteration = 1;
        single_run_constellation_flawed  = [];
        single_run_constellation_correct = [];
        sum_squared_errors_flawed = zeros(num_RE, 1);
        sum_squared_errors_correct = zeros(num_RE, 1);
        successful_decodes = 0;
        successful_decodes2 = 0;
        
        for i = 1:num_simulations
            if ~strcmp(channel_type, 'off')

            % modulacja OFDM
            [txWaveform, ofdm_info] = lteOFDMModulate(enb_ofdm, full_grid);
        
            %config kanalu Rayleigha
            cfg_fading.SamplingRate       = ofdm_info.SamplingRate;
            cfg_fading.DelayProfile       = 'Custom';
            cfg_fading.PathDelays         = pathDelays;
            cfg_fading.AveragePathGaindB  = pathPowers;
            cfg_fading.DopplerFreq        = maxDoppler;
            cfg_fading.NTerms             = 16;
            cfg_fading.ModelType          = 'GMEDS';
            cfg_fading.InitPhase          = 'Random';
            cfg_fading.NormalizePathGains = 'On';
            cfg_fading.NormalizeTxAnts    = 'On';
            cfg_fading.Seed               = randi(1e6);
            cfg_fading.NRxAnts            = 1;
            cfg_fading.MIMOCorrelation    = 'Low';
            cfg_fading.InitTime           = 0;
        
            %zaniki Rayleigha
            rxWaveform = lteFadingChannel(cfg_fading, txWaveform);
        
            %skalowany SNR w dziedzinie czasu wziety z https://www.mathworks.com/help/5g/ug/snr-definition-used-in-link-simulations.html
            SNR_lin = 10^(SNR_dB / 10);
            % z racji ze bierzemy jedynie 12 subcarriers NBIoT to sqrt(12/72) - bez tego za duzy
            % noise(x6)
            N0 = sqrt(12/72) / sqrt(double(ofdm_info.Nfft) * SNR_lin);
            rxWaveform = rxWaveform + N0 * complex(randn(size(rxWaveform)), randn(size(rxWaveform)));
        
            %demodulacja OFDM
            rx_full_grid = lteOFDMDemodulate(enb_ofdm, rxWaveform);
        
            %z full grida wyciagniecie jedynie podramki z nb iot 
            rx_grid_one_run = rx_full_grid(sc_offset : sc_offset+11, :);
        
            else
            rx_grid_one_run = awgn(re_NPBCH_grid, SNR_dB, 'measured');
            end
            % estymacja pilotów NRS za pomocą metody LS (Least Squares)
            [nrs_r, ~] = ind2sub(size(re_NPBCH_grid), nrs_indices);
            pilot_subs = [1 4 7 10];
            all_subs = (1:12)';          
            pilots_correct = zeros(4,1);
            for idx = 1:4
                k = pilot_subs(idx);
                mask = (nrs_r == k);
                pilots_correct(idx) = mean(rx_grid_one_run(nrs_indices(mask))./re_NPBCH_grid(nrs_indices(mask)));
            end
            % interpolacja częstotliwościowa
            interpolation_correct = interp1(pilot_subs', pilots_correct, all_subs, 'linear', 'extrap');
            
            % korekcja MMSE na poszczegolnych nośnych — korekcja poprawna
            noise_samples_correct = [];
            for idx = 1:4
                k = pilot_subs(idx);
                mask = (nrs_r == k);
                pilot_rx  = rx_grid_one_run(nrs_indices(mask));
                pilot_ref = re_NPBCH_grid(nrs_indices(mask));
                H_est = pilots_correct(idx);
                noise_samples_correct = [noise_samples_correct; pilot_rx - H_est * pilot_ref];
            end
            modified_noise_inc = mean(abs(noise_samples_correct).^2);
            eq_grid_correct_one_run = zeros(size(rx_grid_one_run));
            for k = 1:12
                H_k = interpolation_correct(k);
                eq_grid_correct_one_run(k,:) = rx_grid_one_run(k,:) .* conj(H_k) / (abs(H_k)^2 + modified_noise_inc);
            end
            
            % korekcja błędna — błąd fazy na pilotach NRS
            grid_phase_error = re_NPBCH_grid;
            phase_error = exp(1i * phase_error_rad);
            grid_phase_error(nrs_indices) = grid_phase_error(nrs_indices) * phase_error;
            
            est_phase_error = zeros(4,1);
            for idx = 1:4
                k = pilot_subs(idx);
                mask = (nrs_r == k);
                est_phase_error(idx) = mean(rx_grid_one_run(nrs_indices(mask)) ./ grid_phase_error(nrs_indices(mask)));
            end
            % interpolacja częstotliwościowa
            Interpolation_phase_error = interp1(pilot_subs', est_phase_error, all_subs, 'linear', 'extrap');
            
            % korekcja MMSE na poszczegolnych nośnych — korekcja błędna
            noise_samples_flawed = [];
            for idx = 1:4
                k = pilot_subs(idx);
                mask = (nrs_r == k);
                pilot_rx  = rx_grid_one_run(nrs_indices(mask));
                pilot_ref = grid_phase_error(nrs_indices(mask));
                H_est = est_phase_error(idx);
                noise_samples_flawed = [noise_samples_flawed; pilot_rx - H_est * pilot_ref];
            end
            modified_noise_inc_flawed = mean(abs(noise_samples_flawed).^2);
            eq_grid_flawed_one_run = zeros(size(rx_grid_one_run));
            for k = 1:12
                H_k = Interpolation_phase_error(k);
                eq_grid_flawed_one_run(k,:) = rx_grid_one_run(k,:) .* conj(H_k) / (abs(H_k)^2 + modified_noise_inc_flawed);
            end
            % normalizacja amplitudy po MMSE - kanał wychodzacy po korekcji
            % MMSE zmniejsza ampltude i potrzeba znormalizowania go
            scale_correct = mean(abs(interpolation_correct).^2) / mean(abs(interpolation_correct).^2 + modified_noise_inc);
            eq_grid_correct_one_run = eq_grid_correct_one_run / scale_correct;

            % obliczanie EVM dla każdego RE
            sym_flawed  = eq_grid_flawed_one_run(data_indices);
            sym_correct = eq_grid_correct_one_run(data_indices);

            if i == plot_iteration
                single_run_constellation_flawed  = sym_flawed;
                single_run_constellation_correct = sym_correct;
            end
            % wektorowo dla kazdego RE z otrzymanej wartosci porownuje z
            % referencyjnym a nastepnie wykorzystywana jest suma kwadratów
            error_vector_flawed =   sym_flawed - default_value_of_ind_NPBCH;
            sum_squared_errors_flawed = sum_squared_errors_flawed + abs(error_vector_flawed).^2;
            
            error_vector_correct = sym_correct - default_value_of_ind_NPBCH;
            sum_squared_errors_correct = sum_squared_errors_correct + abs(error_vector_correct).^2;
            % MIB decode
            npbch_symbols_correct = eq_grid_correct_one_run(data_indices);
            statein = [];
            [decoderOut,stateout,symbols,nfmod64,trblk,NBRefP] = lteNPBCHDecode(enb,npbch_symbols_correct,statein);
            if NBRefP > 0
                successful_decodes = successful_decodes + 1;
            end
            
            npbch_symbols_flawed = eq_grid_flawed_one_run(data_indices);
            statein2 = [];
            [decoderOut2,stateout2,symbols2,nfmod64_2,trblk2,NBRefP2] = lteNPBCHDecode(enb,npbch_symbols_flawed,statein2);
            if NBRefP2 > 0
                successful_decodes2 = successful_decodes2 + 1;
            end
        end
        
        % dla plot_iteration = 1, jedna wybrana iteracja do wykresu
        % konstelacji
        plot_constellation_flawed  = single_run_constellation_flawed;
        plot_constellation_correct = single_run_constellation_correct;
        
        mean_squared_error_flawed = sum_squared_errors_flawed / num_simulations;
        mean_squared_error_correct = sum_squared_errors_correct / num_simulations;
        
        reference_power_per_RE = abs(default_value_of_ind_NPBCH).^2;
        
        evm_per_RE_flawed = sqrt(mean_squared_error_flawed ./ reference_power_per_RE) * 100;
        evm_per_RE_correct = sqrt(mean_squared_error_correct ./ reference_power_per_RE) * 100;
        
        avg_evm_flawed = mean(evm_per_RE_flawed);
        avg_evm_correct = mean(evm_per_RE_correct);
        % BLER charakterystyka
        bler_correct_array(phase_idx) = 100*(1-successful_decodes/num_simulations);
        bler_flawed_array(phase_idx) = 100*(1-successful_decodes2/num_simulations);
        phase_deg_array(phase_idx) = phase_error_deg;
        
        fprintf(' EVM poprawna korekcja: %.2f%%, EVM błędna korekcja: %.2f%%\n', avg_evm_correct, avg_evm_flawed);
        fprintf(' BLER poprawna korekcja: %.2f%%, BLER błędna korekcja: %.2f%%\n', bler_correct_array(phase_idx), bler_flawed_array(phase_idx));
        % oddzielny figure dla każdego SNR
        subplot(3, cols, phase_idx);
        plot(real(plot_constellation_correct), imag(plot_constellation_correct), 'go','MarkerSize', 8, 'MarkerFaceColor', 'g', 'LineWidth', 1.5);
        hold on;
        plot(real(plot_constellation_flawed), imag(plot_constellation_flawed), 'ro','MarkerSize', 8, 'MarkerFaceColor', 'r', 'LineWidth', 1.5);
        
        qpsk_ref = 0.99 * exp(1i * [pi/4, 3*pi/4, 5*pi/4, 7*pi/4]);
        plot(real(qpsk_ref), imag(qpsk_ref), 'ko', 'MarkerSize', 10, 'LineWidth', 2);
        
        grid on; axis square;
        xlim([-1.5 1.5]); ylim([-1.5 1.5]);
        
        title(sprintf('Faza: %.1f° | EVM: %.1f%% vs %.1f%%', phase_error_deg, avg_evm_correct, avg_evm_flawed), 'FontSize', 9);
        
        if phase_idx == 1
            legend('Poprawna korekcja', 'Błędna korekcja', 'Punkty referencyjne QPSK', 'Location', 'best', 'FontSize', 7);
        end
       
    end
    
    subplot(3, 1, 3);
    
    x = 1:num_phases;
    bar_width = 0.35;
    
    bar(x - bar_width/2, bler_correct_array, bar_width, 'FaceColor', 'g', 'EdgeColor', 'k', 'LineWidth', 1.2);
    hold on;
    bar(x + bar_width/2, bler_flawed_array, bar_width, 'FaceColor', 'r', 'EdgeColor', 'k', 'LineWidth', 1.2);
    grid on;
    xlabel('Błąd fazy [°]', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('BLER [%]', 'FontSize', 12, 'FontWeight', 'bold');
    title('Charakterystyka BLER vs Błąd Fazy', 'FontSize', 12, 'FontWeight', 'bold');
    xticks(x);
    xticklabels(compose('%.1f°', phase_deg_array));
  
    legend('Poprawna korekcja', 'Błędna korekcja', 'Location', 'best', 'FontSize', 10);
    ylim([0 105]);
    
    for i = 1:num_phases
        text(i - bar_width/2, bler_correct_array(i) + 2, sprintf('%.1f%%', bler_correct_array(i)), 'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
        text(i + bar_width/2, bler_flawed_array(i) + 2, sprintf('%.1f%%', bler_flawed_array(i)),'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
    end
    
    sgtitle(sprintf('SNR = %d dB (Kanał: %s, %d symulacji)', SNR_dB, channel_type, num_simulations), 'FontSize', 14, 'FontWeight', 'bold');
end