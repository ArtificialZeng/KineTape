# Dynamic calibration: two additional snapshots

Assume constant diagonal mass and damping, \(M=\operatorname{diag}(m_i)>0\), \(C=\operatorname{diag}(c_i)\ge0\), with no hidden actuator dynamics, friction or memory. With floors withdrawn, known loads removed and force sign chosen as actuator effort, each synchronized reading satisfies
\[
r_{is}=y_{is}-(Kx_s)_i=m_i\ddot x_{is}+c_i\dot x_{is}+e_{is}.
\]
Static poses contribute zero rows to this regression. **Two additional full-field snapshots are sufficient and worst-case necessary**, independent of grid size, provided every node's acceleration and velocity columns are independent. Otherwise a nonzero null direction permits small parameter changes at an interior point preserving every reading. A future input can distinguish them: from rest a load reveals mass through initial acceleration; at nonzero velocity damping affects acceleration.

For positive scales \(A,V\), form \(D_i[s,:]=(\ddot x_{is}/A,\dot x_{is}/V)\) and \(\theta_i=(Am_i,Vc_i)^T\). Command all pads together. Two separate smooth passes through \(x=0\) with respective \((\ddot x,\dot x)=(A,0),(0,V)\) at every pad give \(D_i=I\): divide the first force by \(A\), the second by \(V\). Zero displacement also suppresses stiffness-subtraction error. Alternatively one sinusoid supplies both directions a quarter period apart, with stiffness subtraction at its extremum.

For measured design \(\widehat D_i=D_i+E_i\) of full column rank, least squares gives
\[
\|\widehat\theta_i-\theta_i\|_2\le
\frac{\|b_i\|_2+\|E_i\|_2\|\theta_i\|_2}{\sigma_{\min}(\widehat D_i)},
\]
where \(b_i\) includes force and stiffness-subtraction errors. With exact kinematics and identity design, bounded force error \(\epsilon\) gives errors at most \(\epsilon/A,\epsilon/V\). At fixed prescribed motion, effort error is bounded by \(|\ddot x_i||\delta m_i|+|\dot x_i||\delta c_i|\) for exact \(K\).

Given initial state, loads and a well-posed contact law, solve
\[
M\ddot x+C\dot x+Kx=f+\lambda,\qquad 0\le x-h\perp\lambda\ge0.
\]
On sustained contact with a fixed floor, \(\lambda_i=(Kx)_i-f_i\); its error is at most \(\|K_{i,:}\|_2\|\delta x\|_2\) for unchanged contact and exact loads. Switching can shift discontinuities. Rigid impacts require an impact rule and predict impulses, not peak forces without a compliant model.

Two snapshots count independent force equations per pad, not trajectories, raw displacement samples, tracking time or simulation steps. Differentiation, synchronization, bandwidth and noise may require many samples; oversampling proportional regressors cannot restore rank.
